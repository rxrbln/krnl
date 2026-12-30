// Volatile RAM-backed tmpfs filesystem server (mountable at "/" or "/tmp")
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fs_space.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/read_all.h"
#include "common/record_lock.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "usr/usr.h"

namespace {

constexpr uint32_t kBlockSz = 4096u;
constexpr uint16_t kIfFifo = 0010000u, kIfDir = 0040000u, kIfReg = 0100000u, kIfLnk = 0120000u;

abi::ClockTime now(abi::IoRing& ring) {
    abi::ClockTime ct{};
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&ct),
                                       sizeof(ct), abi::kClockRealtime, 105));
    return ct;
}

struct Entry;

struct Node {
    abi::ClockTime atime{}, mtime{}, ctime{};
    usr::Owner owner{};
    uint16_t type = kIfReg;
    bool is_note = false;
    uint32_t ino = 0u;
    uint32_t opens = 0u;
    uint32_t links = 0u;       // names
    Node* parent = nullptr;    // of a directory, none once it is deleted
    Entry* entries = nullptr;  // in a directory
    uint8_t* data = nullptr;
    size_t size = 0u;
    size_t cap = 0u;

    bool is_dir() const { return type == kIfDir; }
    bool is_link() const { return type == kIfLnk; } // to data
};

// A name in a directory; the text follows the structure
struct Entry {
    Node* node;
    Entry *next, *prev;
    size_t len;

    char* name() { return reinterpret_cast<char*>(this + 1); }
    const char* name() const { return reinterpret_cast<const char*>(this + 1); }
};

struct OpenFid {
    bool used = false;
    bool readable = false;
    bool writable = false;
    Node* node = nullptr;
};

class Tmpfs {
public:
    using Node = ::Node*;

    bool init(abi::IoRing& ring) {
        // Half of the memory, like others do it
        usr::Vec<char> info;
        uint64_t pages = 0u;
        static constexpr char kTotal[] = "total_pages=";
        if (usr::read_all(ring, "/proc/meminfo", info))
            for (const char* p = info.data(); *p; ++p)
                if (usr::starts_with(p, kTotal)) {
                    for (p += sizeof(kTotal) - 1u; *p >= '0' && *p <= '9'; ++p) pages = pages * 10u + static_cast<uint64_t>(*p - '0');
                    break;
                }
        limit_ = pages * kBlockSz / 2u;
        root_ = make(nullptr, "/", 1u, {}, kIfDir);
        return root_ != nullptr;
    }

    Node root() const { return root_; }
    bool is_dir(const Node& n) const { return n->is_dir(); }
    bool is_link(const Node& n) const { return n->is_link(); }
    bool read_link(const Node& n, usr::Vec<char>& out) const { return out.append(reinterpret_cast<const char*>(n->data), n->size); }
    bool same(const Node& a, const Node& b) const { return a == b; }
    usr::Owner owner(const Node& n) const { return n->owner; }

    int32_t lookup(const Node& dir, const char* name, size_t len, Node& out) const {
        if (len == 2u && name[0] == '.' && name[1] == '.') {
            out = dir->parent ? dir->parent : root_;
            return abi::kErrOk;
        }
        const Entry* const e = find(dir, name, len);
        if (!e) return abi::kErrNoEnt;
        out = e->node;
        return abi::kErrOk;
    }

    // nullptr without memory
    Node make(Node dir, const char* name, size_t len, const usr::Owner& owner, uint16_t type, bool is_note = false) {
        auto* n = used_ + sizeof(::Node) <= limit_ ? static_cast<Node>(usr::malloc(sizeof(::Node))) : nullptr;
        if (!n) return nullptr;
        *n = ::Node{};
        n->owner = owner;
        n->type = type;
        n->is_note = is_note;
        n->ino = ++last_ino_;
        used_ += sizeof(::Node);
        ++nodes_;
        if (!dir) n->links = 1u; // the root
        else if (!link(n, dir, name, len)) {
            release(n);
            return nullptr;
        }
        return n;
    }

    // Another name for n. False without memory
    bool link(Node n, Node dir, const char* name, size_t len) {
        Entry* const e = make_entry(name, len);
        if (e) insert(e, n, dir);
        return e;
    }

    // An open file stays until its last close.
    void close(Node n) {
        if (--n->opens == 0u && n->links == 0u) release(n);
    }

    void remove(Node dir, const char* name, size_t len) {
        Entry* const e = find(dir, name, len);
        Node const n = e->node;
        take_out(e, dir);
        if (n->links == 0u && n->opens == 0u) release(n);
    }

    // What had the new name before loses it.
    bool rename(const usr::Walked<Node>& from, const usr::Walked<Node>& to, bool replace) {
        Entry* const e = make_entry(to.name, to.len);
        if (!e) return false;
        if (replace) remove(to.dir, to.name, to.len);
        take_out(find(from.dir, from.name, from.len), from.dir);
        insert(e, from.node, to.dir);
        return true;
    }

    // Bytes from the old to a larger size read as zeros.
    int32_t resize(::Node& n, uint64_t size) {
        if (size == 0u) {
            if (n.data) {
                usr::free(n.data);
                used_ -= n.cap;
                n.data = nullptr;
                n.cap = 0u;
            }
            n.size = 0u;
            return abi::kErrOk;
        }
        if (size > n.cap) {
            if (size > limit_ || size > (~size_t{0} / 2u) || used_ - n.cap + size > limit_) return abi::kErrNoMem;
            uint64_t cap = n.cap ? uint64_t{n.cap} * 2u : 256u;
            while (cap < size) cap *= 2u;
            if (used_ - n.cap + cap > limit_ || cap > (~size_t{0} / 2u)) cap = size;
            auto* p = static_cast<uint8_t*>(usr::malloc(static_cast<size_t>(cap)));
            if (!p) return abi::kErrNoMem;
            if (n.size) __builtin_memcpy(p, n.data, n.size);
            usr::free(n.data);
            used_ += cap - n.cap;
            n.data = p;
            n.cap = static_cast<size_t>(cap);
        } else if (n.cap > 4096u && size < n.cap / 4u) {
            auto* p = static_cast<uint8_t*>(usr::malloc(static_cast<size_t>(size)));
            if (p) {
                __builtin_memcpy(p, n.data, static_cast<size_t>(size));
                usr::free(n.data);
                used_ -= n.cap - size;
                n.data = p;
                n.cap = static_cast<size_t>(size);
            }
        }
        if (size > n.size) __builtin_memset(n.data + n.size, 0, static_cast<size_t>(size) - n.size);
        n.size = static_cast<size_t>(size);
        return abi::kErrOk;
    }

    abi::FsSpace space() const {
        const uint64_t all = limit_ / kBlockSz, used = (used_ + kBlockSz - 1u) / kBlockSz;
        const uint64_t left = used < all ? all - used : 0u;
        return {.blocks = all, .free_blocks = left, .available_blocks = left, .inodes = nodes_ + (limit_ - used_) / sizeof(::Node),
                .free_inodes = (limit_ - used_) / sizeof(::Node), .block_size = kBlockSz, .type = 0x01021994};
    }

private:
    static Entry* find(Node dir, const char* name, size_t len) {
        for (Entry* e = dir->entries; e; e = e->next)
            if (e->len == len && __builtin_memcmp(e->name(), name, len) == 0) return e;
        return nullptr;
    }

    Entry* make_entry(const char* name, size_t len) {
        const size_t bytes = sizeof(Entry) + len;
        auto* e = used_ + bytes <= limit_ ? static_cast<Entry*>(usr::malloc(bytes)) : nullptr;
        if (!e) return nullptr;
        *e = {nullptr, nullptr, nullptr, len};
        __builtin_memcpy(e->name(), name, len);
        used_ += bytes;
        return e;
    }

    void insert(Entry* e, Node n, Node dir) {
        e->node = n;
        e->next = dir->entries;
        if (e->next) e->next->prev = e;
        dir->entries = e;
        ++n->links;
        if (n->is_dir()) n->parent = dir;
    }

    void take_out(Entry* e, Node dir) {
        if (e->next) e->next->prev = e->prev;
        if (e->prev) e->prev->next = e->next;
        else dir->entries = e->next;
        --e->node->links;
        e->node->parent = nullptr;
        used_ -= sizeof(Entry) + e->len;
        usr::free(e);
    }

    void release(Node n) {
        used_ -= n->cap + sizeof(::Node);
        --nodes_;
        usr::free(n->data);
        usr::free(n);
    }

    Node root_ = nullptr;
    uint64_t limit_ = 0u, used_ = 0u, nodes_ = 0u;
    uint32_t last_ino_ = 0u;
};

using Walked = usr::Walked<Node*>;

Tmpfs g_fs;
usr::OpenFiles<OpenFid> g_fids;

bool is_ancestor(const Node* anc, const Node* node) {
    while (node && node != anc) node = node->parent;
    return node != nullptr;
}

bool init_tree(bool is_root, bool nfs) {
    Node* const root = g_fs.root();
    constexpr usr::Owner kShared{0, 0, 01777};
    Node* tmp = root;
    if (is_root) {
        static constexpr const char* kDirs[] = {"boot", "dev", "etc", "mnt", "proc", "srv"};
        for (const char* d : kDirs)
            if (!g_fs.make(root, d, usr::cstr_len(d), {}, kIfDir)) return false;
        if (nfs && !g_fs.make(root, "nfs", 3u, {}, kIfDir)) return false;
        tmp = g_fs.make(root, "tmp", 3u, kShared, kIfDir);
    } else {
        root->owner = kShared;
    }
    return tmp && g_fs.make(tmp, "note", 4u, {0, 0, 0644}, kIfReg, true);
}

int32_t open_file(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcPathView pv(ring, msg);
    if (!pv.ok()) return abi::kErrInval;
    if (usr::is_fs_space(pv)) return usr::open_fs_space(msg.file_offset);
    const usr::Client who(ring, msg);
    Walked at;
    const int32_t found = usr::walk(g_fs, who, pv.data(), pv.len(), abi::follow_open(static_cast<uint32_t>(msg.file_offset)), at);
    const int32_t status = usr::may_open(g_fs, who, found, at, msg.file_offset);
    if (status < 0) return status;
    if (found == abi::kErrOk && at.node->is_dir() && (msg.file_offset & abi::kOpenWrite) != 0u) return abi::kErrInval;
    const int32_t slot = g_fids.free_slot();
    if (slot < 0) return abi::kErrNoMem;
    if (found < 0) {
        at.node = g_fs.make(at.dir, at.name, at.len,
                            who.creates(at.dir->owner, abi::creation_mode(static_cast<uint32_t>(msg.file_offset), 0644u), false), kIfReg);
        if (!at.node) return abi::kErrNoMem;
        at.node->atime = at.node->mtime = at.node->ctime = at.dir->mtime = now(ring);
    } else if ((msg.file_offset & abi::kOpenTrunc) != 0u && at.node->type == kIfReg) {
        (void)g_fs.resize(*at.node, 0u);
        if (msg.client_uid != 0u) {
            at.node->owner.mode &= static_cast<uint16_t>(~04000u);
            if (at.node->owner.mode & 0010u) at.node->owner.mode &= static_cast<uint16_t>(~02000u);
        }
        at.node->mtime = now(ring);
    }
    ++at.node->opens;
    g_fids[slot] = {true, (msg.file_offset & abi::kOpenRead) != 0u, (msg.file_offset & abi::kOpenWrite) != 0u, at.node};
    return slot + 1;
}

int32_t write_file(abi::IoRing& ring, const abi::IpcMsg& msg, const char* client_page) {
    if (!g_fids.open(msg.fid)) return abi::kErrBadFd;
    Node& n = *g_fids[msg.fid - 1u].node;
    if (!g_fids[msg.fid - 1u].writable) return abi::kErrPerm;
    if (n.is_dir()) return abi::kErrInval;
    size_t len = msg.len;
    if (!msg.shm_id && len > sizeof(msg.data)) len = sizeof(msg.data);
    const char* const src = !msg.shm_id ? msg.data : client_page ? client_page + msg.shm_offset : nullptr;
    if (!src) return abi::kErrInval;
    if (len == 0u) return 0;
    const uint64_t off = (msg.reserved & abi::kIpcFlagAppend) != 0u ? n.size : msg.file_offset;
    if (off + len < off) return abi::kErrInval;
    if (off + len > n.size) {
        const int32_t status = g_fs.resize(n, off + len);
        if (status < 0) return status;
    }
    __builtin_memcpy(n.data + off, src, len);
    if (msg.client_uid != 0u) {
        n.owner.mode &= static_cast<uint16_t>(~04000u);
        if (n.owner.mode & 0010u) n.owner.mode &= static_cast<uint16_t>(~02000u);
    }
    n.mtime = now(ring);
#if !defined(KRNL_INTERACTIVE)
    // Fault-injection hook for watchdog crash-recovery testing on /tmp/note (disabled in interactive/production builds).
    if (n.is_note && (msg.client_caps & abi::kCapSuper) != 0 && usr::str_eq(src, len, "__CRASH__")) {
        volatile uint32_t* bad = reinterpret_cast<volatile uint32_t*>(0x4);
        *bad = 0xDEADu;
    }
#endif
    return static_cast<int32_t>(len);
}

int32_t make_dir(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcPathView pv(ring, msg);
    if (!pv.ok()) return abi::kErrInval;
    const usr::Client who(ring, msg);
    Walked at;
    const int32_t status = usr::may_create(g_fs, who, usr::walk(g_fs, who, pv.data(), pv.len(), false, at), at);
    if (status < 0) return status;
    const auto mode = abi::creation_mode(static_cast<uint32_t>(msg.file_offset), 0755u);
    Node* const n = g_fs.make(at.dir, at.name, at.len, who.creates(at.dir->owner, mode, true), kIfDir);
    if (!n) return abi::kErrNoMem;
    n->atime = n->mtime = n->ctime = at.dir->mtime = now(ring);
    return abi::kErrOk;
}

int32_t make_link(abi::IoRing& ring, const usr::Client& who, const abi::IpcMsg& msg, const char* target) {
    const usr::IpcPathView pv(ring, msg);
    size_t len = 0u;
    while (len < 4096u && target[len]) ++len;
    if (!pv.ok() || len == 0u || len == 4096u) return abi::kErrInval;
    Walked at;
    int32_t status = usr::may_create(g_fs, who, usr::walk(g_fs, who, pv.data(), pv.len(), false, at), at);
    if (status < 0) return status;
    Node* const n = g_fs.make(at.dir, at.name, at.len, who.creates(at.dir->owner, 0777u, false), kIfLnk);
    if (!n) return abi::kErrNoMem;
    status = g_fs.resize(*n, len);
    if (status < 0) {
        g_fs.remove(at.dir, at.name, at.len);
        return status;
    }
    __builtin_memcpy(n->data, target, len);
    n->atime = n->mtime = n->ctime = at.dir->mtime = now(ring);
    return abi::kErrOk;
}

int32_t remove_file(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcPathView pv(ring, msg);
    if (!pv.ok()) return abi::kErrInval;
    const usr::Client who(ring, msg);
    Walked at;
    const int32_t status = usr::may_remove(g_fs, who, usr::walk(g_fs, who, pv.data(), pv.len(), false, at), at, msg.file_offset);
    if (status < 0) return status;
    if (at.node->entries) return abi::kErrNotEmpty;
    at.dir->mtime = at.node->ctime = now(ring);
    g_fs.remove(at.dir, at.name, at.len);
    return abi::kErrOk;
}

int32_t rename_file(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcRenamePaths rp(ring, msg);
    if (!rp.ok()) return abi::kErrInval;
    const usr::Client who(ring, msg);
    Walked from, to;
    int32_t to_found = 0;
    const int32_t found = usr::walk_rename(g_fs, who, rp.src(), rp.slen(), rp.dst(), rp.dlen(), from, to, to_found);
    const int32_t status = usr::may_rename(g_fs, who, found, from, to_found, to);
    if (status < 0) return status;
    Node* const old = to_found == abi::kErrOk ? to.node : nullptr;
    if (old == from.node) return abi::kErrOk; // also for two names of one file
    if (is_ancestor(from.node, to.dir) || (old && old->is_dir() != from.node->is_dir())) return abi::kErrInval;
    if (old && old->entries) return abi::kErrNotEmpty;
    if (!g_fs.rename(from, to, old)) return abi::kErrNoMem;
    from.dir->mtime = to.dir->mtime = now(ring);
    return abi::kErrOk;
}

// Another name for a file; a symbolic link gets one itself.
int32_t link_file(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcRenamePaths rp(ring, msg);
    if (!rp.ok()) return abi::kErrInval;
    const usr::Client who(ring, msg);
    Walked at, to;
    int32_t to_found = 0;
    const int32_t found = usr::walk_rename(g_fs, who, rp.src(), rp.slen(), rp.dst(), rp.dlen(), at, to, to_found);
    const int32_t status = found < 0 ? found : usr::may_create(g_fs, who, to_found, to);
    if (status < 0) return status;
    if (at.node->is_dir() || !who.may_link(at.node->owner, at.node->type == kIfReg)) return abi::kErrPerm;
    if (!g_fs.link(at.node, to.dir, to.name, to.len)) return abi::kErrNoMem;
    at.node->ctime = to.dir->mtime = now(ring);
    return abi::kErrOk;
}

// The file of a request with a fid or a path, nullptr with the reason in status
Node* find(abi::IoRing& ring, const usr::Client& who, const abi::IpcMsg& msg, bool follow, int32_t& status) {
    if (msg.fid != 0u) {
        status = abi::kErrBadFd;
        return g_fids.open(msg.fid) ? g_fids[msg.fid - 1u].node : nullptr;
    }
    const usr::IpcPathView pv(ring, msg);
    Walked at;
    status = pv.ok() ? usr::walk(g_fs, who, pv.data(), pv.len(), follow, at) : static_cast<int32_t>(abi::kErrInval);
    return status < 0 ? nullptr : at.node;
}

int32_t file_control(usr::RecordLocks& locks, abi::IoRing& ring, const abi::IpcMsg& msg) {
    using Op = abi::FileControl;
    const auto op = static_cast<Op>(static_cast<uint32_t>(msg.file_offset));
    if (op == Op::kSync) return abi::kErrOk;
    char* const page = usr::map_client_shm(ring, static_cast<uint32_t>(msg.file_offset >> 32), 0u, 4096u);
    if (!page) return abi::kErrInval;
    if (op == Op::kGetLock || op == Op::kSetLock) {
        if (!msg.fid) return abi::kErrInval;
        if (!g_fids.open(msg.fid)) return abi::kErrBadFd;
        const auto& file = g_fids[msg.fid - 1u];
        return usr::file_lock(locks, file.node->ino, msg.client_id, op, page, file.readable, file.writable);
    }
    const usr::Client who(ring, msg);
    if (op == Op::kMkfifo) {
        if (msg.fid) return abi::kErrInval;
        const usr::IpcPathView path(ring, msg);
        if (!path.ok()) return abi::kErrInval;
        Walked at;
        const int32_t rc = usr::may_create(g_fs, who, usr::walk(g_fs, who, path.data(), path.len(), false, at), at);
        if (rc < 0) return rc;
        abi::FileAttributes a;
        __builtin_memcpy(&a, page, sizeof(a));
        Node* n = g_fs.make(at.dir, at.name, at.len, who.creates(at.dir->owner, a.mode & 0777u, false), kIfFifo);
        if (!n) return abi::kErrNoMem;
        n->atime = n->mtime = n->ctime = at.dir->mtime = now(ring);
        return abi::kErrOk;
    }
    if (op == Op::kSymlink) return msg.fid ? static_cast<int32_t>(abi::kErrInval) : make_link(ring, who, msg, page);
    int32_t status = 0;
    Node* const n = find(ring, who, msg, op != Op::kLstat && op != Op::kReadlink, status);
    if (!n) return status;
    if (op == Op::kReadlink) {
        if (!n->is_link()) return abi::kErrInval;
        __builtin_memcpy(page, n->data, n->size);
        return static_cast<int32_t>(n->size);
    }
    abi::FileAttributes a{};
    if (op == Op::kStat || op == Op::kLstat) {
        a.inode = n->ino;
        a.mode = static_cast<uint32_t>(n->type | n->owner.mode);
        a.size = static_cast<uint32_t>(n->size);
        a.blocks = static_cast<uint32_t>((n->cap + 511u) / 512u);
        a.block_size = kBlockSz;
        a.links = n->links;
        a.uid = n->owner.uid;
        a.gid = n->owner.gid;
        a.atime = static_cast<uint32_t>(n->atime.sec);
        a.mtime = static_cast<uint32_t>(n->mtime.sec);
        a.ctime = static_cast<uint32_t>(n->ctime.sec);
        __builtin_memcpy(page, &a, sizeof(a));
        return abi::kErrOk;
    }
    __builtin_memcpy(&a, page, sizeof(a));
    status = who.change(n->owner, op, a);
    if (status < 0) return status;
    if (op == Op::kSetTimes) n->atime = {a.atime, 0u, 0u}, n->mtime = {a.mtime, 0u, 0u};
    n->ctime = now(ring);
    return abi::kErrOk;
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    bool nfs = false;
    char mount_at[64] = "/";
    {
        usr::Vec<char> args;
        if (usr::read_all(ring, "/proc/args", args) && !args.empty()) {
            size_t n = 0u;
            while (n < args.size() && args[n] != '\0' && args[n] != ' ' && args[n] != '\n') ++n;
            if (n > 0u && n < sizeof(mount_at) && args[0] == '/') {
                for (size_t i = 0; i < n; ++i) mount_at[i] = args[i];
                mount_at[n] = '\0';
                // Init requests a mount point only when booting with nfs=.
                nfs = usr::str_eq(args.data() + n, " nfs");
            }
        }
    }
    if (!g_fs.init(ring) || !init_tree(usr::str_eq(mount_at, "/"), nfs)) usr::exit(ring, 1);

    // All entries in the initial tree share the mount time.
    const auto mounted = now(ring);
    auto stamp = [&](auto& self, Node* n) -> void {
        n->atime = n->mtime = n->ctime = mounted;
        for (const Entry* e = n->entries; e; e = e->next) self(self, e->node);
    };
    stamp(stamp, g_fs.root());

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0,
                               reinterpret_cast<uintptr_t>(mount_at),
                               static_cast<uint32_t>(usr::cstr_len(mount_at)),
                               abi::kServePrefix | abi::kServeFiles | abi::kServeFsSpace | abi::kServeFileControl, 101);
    usr::set_serve_fstype(serve, "tmpfs");
    const int32_t ep = usr::ring_call(ring, serve);
    if (ep < 0) usr::exit(ring, 1);

    usr::RecordLocks locks;
    abi::IpcMsg msg{};
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             static_cast<uint32_t>(ep),
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 102));
        if (r <= 0) continue;

        int32_t reply_status = abi::kErrInval;
        uint32_t stat_high = 0u;
        const Node* seen = nullptr;
        const bool is_path_shm = (msg.reserved & abi::kIpcFlagPathShm) != 0u;
        const auto op = static_cast<abi::OpCode>(msg.op);
        char* client_page = is_path_shm || op == abi::OpCode::kFileControl
            ? nullptr
            : usr::map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);

        if (op == abi::OpCode::kClose || op == abi::OpCode::kDropLocks) {
            if (g_fids.open(msg.fid)) {
                Node* node = g_fids[msg.fid - 1u].node;
                usr::drop_locks(locks, node->ino, msg.client_id);
                if (op == abi::OpCode::kClose) {
                    g_fs.close(node);
                    g_fids.close(msg.fid);
                }
            }
            reply_status = abi::kErrOk;
        } else if (op == abi::OpCode::kOpen) {
            reply_status = open_file(ring, msg);
        } else if (op == abi::OpCode::kRead) {
            if (msg.shm_id == 0u || !client_page) {
                reply_status = abi::kErrInval;
            } else if (msg.fid == usr::kFsSpaceFid) {
                reply_status = usr::read_fs_space(msg, client_page, g_fs.space(), "tmpfs");
            } else if (!g_fids.open(msg.fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                const Node& n = *g_fids[msg.fid - 1u].node;
                reply_status = n.is_dir()
                    ? g_fids.read_dir(msg.fid, msg.file_offset, client_page + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                          for (const Entry* e = n.entries; e; e = e->next) out.add(e->name(), e->len, e->node->is_dir());
                          return abi::kErrOk;
                      })
                    : static_cast<int32_t>(usr::read_slice(reinterpret_cast<const char*>(n.data), n.size, msg.file_offset,
                                                           client_page + msg.shm_offset, msg.len));
            }
        } else if (op == abi::OpCode::kWrite) {
            reply_status = write_file(ring, msg, client_page);
        } else if (op == abi::OpCode::kFtruncate) {
            if (!g_fids.open(msg.fid) || !g_fids[msg.fid - 1u].writable) {
                reply_status = abi::kErrBadFd;
            } else if (g_fids[msg.fid - 1u].node->type != kIfReg) {
                reply_status = abi::kErrInval;
            } else {
                Node& n = *g_fids[msg.fid - 1u].node;
                reply_status = g_fs.resize(n, msg.file_offset);
                if (reply_status == abi::kErrOk) {
                    if (msg.client_uid != 0u) {
                        n.owner.mode &= static_cast<uint16_t>(~04000u);
                        if (n.owner.mode & 0010u) n.owner.mode &= static_cast<uint16_t>(~02000u);
                    }
                    n.mtime = now(ring);
                }
            }
        } else if (op == abi::OpCode::kMkdir) {
            reply_status = make_dir(ring, msg);
        } else if (op == abi::OpCode::kUnlink) {
            reply_status = remove_file(ring, msg);
        } else if (op == abi::OpCode::kRename) {
            reply_status = rename_file(ring, msg);
        } else if (op == abi::OpCode::kLink) {
            reply_status = link_file(ring, msg);
        } else if (op == abi::OpCode::kFileControl) {
            reply_status = file_control(locks, ring, msg);
        } else if (op == abi::OpCode::kStat) {
            seen = find(ring, usr::Client(ring, msg), msg, !(msg.file_offset & abi::kStatNoFollow), reply_status);
            if (seen) {
                const uint32_t kind = seen->is_dir() ? 2u : seen->is_link() ? 3u : seen->type == kIfFifo ? 5u : 1u;
                const uint32_t size = static_cast<uint32_t>(seen->size);
                stat_high = size >> 28;
                reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
                if (!is_path_shm && msg.shm_id != 0u) {
                    abi::StatInfo st{};
                    st.size = size;
                    st.kind = kind;
                    if (msg.shm_offset > 4096u || sizeof(abi::StatInfo) > 4096u - msg.shm_offset || !client_page)
                        reply_status = abi::kErrInval;
                    else
                        __builtin_memcpy(client_page + msg.shm_offset, &st, sizeof(st));
                }
            }
        } else {
            reply_status = abi::kErrNotImpl;
        }

        auto reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_status), 104);
        if (op == abi::OpCode::kOpen && reply_status > 0 && g_fids.open(static_cast<uint32_t>(reply_status))) {
            const Node& node = *g_fids[reply_status - 1].node;
            if (node.type == kIfFifo || node.type == kIfReg) {
                reply.aux[0] = node.type == kIfFifo ? abi::kReplyFifo : abi::kReplyRegular;
                reply.aux[1] = node.ino;
            }
        }
        if (seen) {
            reply.aux[0] = abi::kReplyStat;
            reply.aux[1] = stat_high | abi::kReplyStatMtime;
            reply.aux[2] = abi::kStatModeValid | seen->owner.mode;
            reply.offset = seen->mtime.sec;
            reply.len = seen->mtime.nsec;
        }
        usr::reply_link(reply);
        usr::ring_call(ring, reply);
    }
}
