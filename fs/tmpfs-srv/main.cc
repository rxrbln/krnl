// Volatile RAM-backed tmpfs filesystem server (mountable at "/" or "/tmp")
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fs_space.h"
#include "common/open_files.h"
#include "common/read_all.h"
#include "common/ring_client.h"
#include "common/shm_map.h"
#include "usr/usr.h"

namespace {

constexpr uint32_t kMaxNodes = 512u;
constexpr uint32_t kNameMax  = 64u;
constexpr uint32_t kBlockSz  = 4096u;
constexpr uint32_t kMaxBlocks = 4096u; // 16 MiB reported capacity

abi::ClockTime now(abi::IoRing& ring) {
    abi::ClockTime ct{};
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClock, 0, reinterpret_cast<uintptr_t>(&ct),
                                       sizeof(ct), abi::kClockRealtime, 105));
    return ct;
}

struct Node {
    abi::ClockTime mtime{};
    bool     used = false;
    bool     is_dir = false;
    bool     is_note = false;
    uint32_t parent = 0u; // 1-based inode (1 = root)
    char     name[kNameMax]{};
    uint32_t name_len = 0u;
    uint8_t* data = nullptr;
    size_t   size = 0u;
    size_t   cap = 0u;
};

struct OpenFid {
    bool     used = false;
    bool     readable = false;
    bool     writable = false;
    bool     append = false;
    uint32_t ino = 0u;
};

Node g_nodes[kMaxNodes]{};
usr::OpenFiles<OpenFid> g_fids;
uint64_t g_used_bytes = 0u;

bool name_eq(const Node& n, const char* s, size_t len) {
    if (n.name_len != len) return false;
    for (size_t i = 0; i < len; ++i)
        if (n.name[i] != s[i]) return false;
    return true;
}

uint32_t alloc_node(uint32_t parent, const char* name, size_t len, bool is_dir, bool is_note = false) {
    if (len == 0 || len >= kNameMax) return 0u;
    for (uint32_t i = 1u; i < kMaxNodes; ++i) {
        if (!g_nodes[i].used) {
            Node& n = g_nodes[i];
            n = Node{};
            n.used = true;
            n.is_dir = is_dir;
            n.is_note = is_note;
            n.parent = parent;
            n.name_len = static_cast<uint32_t>(len);
            for (size_t k = 0; k < len; ++k) n.name[k] = name[k];
            n.name[len] = '\0';
            return i + 1u; // 1-based inode (root is 1)
        }
    }
    return 0u;
}

uint32_t create_node(abi::IoRing& ring, uint32_t parent, const char* name, size_t len, bool is_dir) {
    const uint32_t ino = alloc_node(parent, name, len, is_dir);
    if (ino) g_nodes[ino - 1u].mtime = g_nodes[parent - 1u].mtime = now(ring);
    return ino;
}

void free_node(uint32_t ino) {
    if (ino <= 1u || ino > kMaxNodes) return;
    Node& n = g_nodes[ino - 1u];
    if (!n.used) return;
    if (n.data) {
        g_used_bytes -= n.cap;
        usr::free(n.data);
        n.data = nullptr;
    }
    n.used = false;
    n.size = n.cap = 0u;
}

uint32_t dir_lookup(uint32_t parent, const char* name, size_t len) {
    if (len == 1 && name[0] == '.') return parent;
    if (len == 2 && name[0] == '.' && name[1] == '.') return g_nodes[parent - 1u].parent ? g_nodes[parent - 1u].parent : 1u;
    for (uint32_t i = 1u; i < kMaxNodes; ++i) {
        if (g_nodes[i].used && g_nodes[i].parent == parent && name_eq(g_nodes[i], name, len)) {
            return i + 1u;
        }
    }
    return 0u;
}

bool dir_has_children(uint32_t ino) {
    for (uint32_t i = 1u; i < kMaxNodes; ++i) {
        if (g_nodes[i].used && g_nodes[i].parent == ino) return true;
    }
    return false;
}

struct MissingLeaf {
    uint32_t    parent = 0u;
    const char* name = nullptr;
    size_t      len = 0u;
};

uint32_t resolve_path(const char* rel, size_t rlen, MissingLeaf* missing = nullptr) {
    if (missing) *missing = MissingLeaf{};
    uint32_t cur = 1u;
    size_t pos = 0u;
    while (pos < rlen) {
        while (pos < rlen && rel[pos] == '/') ++pos;
        if (pos >= rlen) break;
        const size_t start = pos;
        while (pos < rlen && rel[pos] != '/') ++pos;
        const size_t clen = pos - start;
        if (!g_nodes[cur - 1u].is_dir) return 0u;
        const uint32_t next = dir_lookup(cur, rel + start, clen);
        if (next == 0u) {
            // Check if this is the final component
            size_t tail = pos;
            while (tail < rlen && rel[tail] == '/') ++tail;
            if (tail >= rlen && missing) {
                missing->parent = cur;
                missing->name = rel + start;
                missing->len = clen;
            }
            return 0u;
        }
        cur = next;
    }
    return cur;
}

bool resolve_parent(const char* rel, size_t rlen, uint32_t& parent_out, const char*& leaf_out, size_t& leaf_len) {
    while (rlen > 0 && rel[rlen - 1] == '/') --rlen;
    if (rlen == 0) return false;
    size_t slash = rlen;
    while (slash > 0 && rel[slash - 1] != '/') --slash;
    leaf_out = rel + slash;
    leaf_len = rlen - slash;
    if (leaf_len == 0 || (leaf_len == 1 && leaf_out[0] == '.') || (leaf_len == 2 && leaf_out[0] == '.' && leaf_out[1] == '.')) {
        return false;
    }
    if (slash == 0) {
        parent_out = 1u;
        return true;
    }
    parent_out = resolve_path(rel, slash - 1u);
    return parent_out != 0u && g_nodes[parent_out - 1u].is_dir;
}

bool ensure_capacity(Node& n, size_t need) {
    if (need <= n.cap) return true;
    size_t ncap = n.cap ? n.cap * 2u : 256u;
    while (ncap < need) ncap *= 2u;
    auto* p = static_cast<uint8_t*>(usr::malloc(ncap));
    if (!p) return false;
    if (n.data && n.size) __builtin_memcpy(p, n.data, n.size);
    if (ncap > n.size) __builtin_memset(p + n.size, 0, ncap - n.size);
    if (n.data) {
        g_used_bytes -= n.cap;
        usr::free(n.data);
    }
    n.data = p;
    n.cap = ncap;
    g_used_bytes += ncap;
    return true;
}

int32_t read_dir_listing(uint32_t ino, uint64_t offset, char* dst, uint32_t len) {
    usr::Vec<char> buf;
    bool first = true;
    for (uint32_t i = 1u; i < kMaxNodes; ++i) {
        const Node& c = g_nodes[i];
        if (!c.used || c.parent != ino) continue;
        if (!first) (void)buf.push('\0');
        first = false;
        for (uint32_t k = 0; k < c.name_len; ++k) (void)buf.push(c.name[k]);
        if (c.is_dir) (void)buf.push('/');
    }
    return static_cast<int32_t>(usr::read_slice(buf.data(), buf.size(), offset, dst, len));
}

bool is_ancestor(uint32_t anc, uint32_t node) {
    uint32_t cur = node;
    while (cur != 0u) {
        if (cur == anc) return true;
        if (cur == 1u) break;
        cur = g_nodes[cur - 1u].parent;
    }
    return false;
}

void init_tree(bool is_root) {
    g_nodes[0] = Node{};
    g_nodes[0].used = true;
    g_nodes[0].is_dir = true;
    g_nodes[0].parent = 1u;
    g_nodes[0].name[0] = '/';
    g_nodes[0].name_len = 1u;

    if (is_root) {
        static constexpr const char* kDirs[] = {"boot", "dev", "etc", "mnt", "proc", "srv", "tmp"};
        uint32_t tmp_ino = 0u;
        for (const char* d : kDirs) {
            const uint32_t ino = alloc_node(1u, d, usr::cstr_len(d), true);
            if (usr::str_eq(d, "tmp")) tmp_ino = ino;
        }
        if (tmp_ino) (void)alloc_node(tmp_ino, "note", 4u, false, true);
    } else {
        (void)alloc_node(1u, "note", 4u, false, true);
    }
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    char mount_at[64] = "/";
    {
        usr::Vec<char> args;
        if (usr::read_all(ring, "/proc/args", args) && !args.empty()) {
            size_t n = 0u;
            while (n < args.size() && args[n] != '\0' && args[n] != ' ' && args[n] != '\n') ++n;
            if (n > 0u && n < sizeof(mount_at) && args[0] == '/') {
                for (size_t i = 0; i < n; ++i) mount_at[i] = args[i];
                mount_at[n] = '\0';
            }
        }
    }
    const bool is_root = usr::str_eq(mount_at, "/");
    init_tree(is_root);

    // All entries in the initial tree share the mount time.
    const auto mounted = now(ring);
    for (auto& node : g_nodes)
        if (node.used) node.mtime = mounted;

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0,
                               reinterpret_cast<uintptr_t>(mount_at),
                               static_cast<uint32_t>(usr::cstr_len(mount_at)),
                               abi::kServePrefix | abi::kServeFiles | abi::kServeFsSpace, 101);
    serve.aux[0] = static_cast<uint32_t>(abi::FsType::kTmpfs);
    const int32_t ep = usr::ring_call(ring, serve);
    if (ep < 0) usr::exit(ring, 1);

    abi::IpcMsg msg{};
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             static_cast<uint32_t>(ep),
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 102));
        if (r <= 0) continue;

        int32_t reply_status = abi::kErrInval;
        uint32_t stat_high = 0u;
        const abi::ClockTime* mtime = nullptr;
        const uint32_t op = msg.op;
        const bool is_path_shm = (msg.reserved & abi::kIpcFlagPathShm) != 0u;
        char* client_page = is_path_shm
            ? nullptr
            : usr::map_client_shm<65536u>(ring, msg.shm_id, msg.shm_offset, msg.len);

        if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            if (g_fids.open(msg.fid)) g_fids.close(msg.fid);
            reply_status = abi::kErrOk;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok()) {
                reply_status = abi::kErrInval;
            } else if (usr::is_fs_space(pv)) {
                reply_status = usr::open_fs_space(msg.file_offset);
            } else {
                const bool excl = abi::must_create(msg.file_offset);
                const bool create = (msg.file_offset & abi::kOpenCreate) != 0u;
                MissingLeaf missing{};
                uint32_t ino = resolve_path(pv.data(), pv.len(), create ? &missing : nullptr);
                if (excl && ino != 0u) {
                    reply_status = abi::kErrExists;
                } else {
                    if (ino == 0u && create && missing.parent != 0u) {
                        ino = create_node(ring, missing.parent, missing.name, missing.len, false);
                    }
                    if (ino == 0u) {
                        reply_status = create && missing.parent != 0u ? abi::kErrNoMem : abi::kErrNoEnt;
                    } else {
                        Node& n = g_nodes[ino - 1u];
                        if ((msg.file_offset & abi::kOpenTrunc) != 0u && (msg.file_offset & abi::kOpenWrite) != 0u && !n.is_dir) {
                            n.size = 0u;
                            n.mtime = now(ring);
                        }
                        const int32_t slot = g_fids.free_slot();
                        if (slot < 0) {
                            reply_status = abi::kErrNoMem;
                        } else {
                            g_fids[slot].used = true;
                            g_fids[slot].readable = (msg.file_offset & abi::kOpenRead) != 0u;
                            g_fids[slot].writable = (msg.file_offset & abi::kOpenWrite) != 0u;
                            g_fids[slot].append = (msg.file_offset & abi::kOpenAppend) != 0u;
                            g_fids[slot].ino = ino;
                            reply_status = slot + 1;
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (msg.shm_id == 0u || !client_page) {
                reply_status = abi::kErrInval;
            } else if (msg.fid == usr::kFsSpaceFid) {
                uint32_t used_inodes = 0u;
                for (uint32_t i = 0u; i < kMaxNodes; ++i)
                    if (g_nodes[i].used) ++used_inodes;
                const uint64_t used_blocks = (g_used_bytes + kBlockSz - 1u) / kBlockSz;
                const uint64_t free_blocks = used_blocks < kMaxBlocks ? (kMaxBlocks - used_blocks) : 0u;
                reply_status = usr::read_fs_space(msg, client_page,
                    {.blocks = kMaxBlocks, .free_blocks = free_blocks, .available_blocks = free_blocks,
                     .inodes = kMaxNodes, .free_inodes = kMaxNodes - used_inodes, .block_size = kBlockSz},
                    "tmpfs");
            } else if (!g_fids.open(msg.fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                const uint32_t ino = g_fids[msg.fid - 1u].ino;
                const Node& n = g_nodes[ino - 1u];
                if (!n.used) {
                    reply_status = abi::kErrNoEnt;
                } else if (n.is_dir) {
                    reply_status = read_dir_listing(ino, msg.file_offset, client_page + msg.shm_offset, msg.len);
                } else {
                    reply_status = static_cast<int32_t>(usr::read_slice(
                        reinterpret_cast<const char*>(n.data), n.size, msg.file_offset,
                        client_page + msg.shm_offset, msg.len));
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            if (!g_fids.open(msg.fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                const OpenFid& f = g_fids[msg.fid - 1u];
                Node& n = g_nodes[f.ino - 1u];
                if (!n.used || n.is_dir) {
                    reply_status = abi::kErrInval;
                } else {
                    size_t nbytes = msg.len;
                    if (!msg.shm_id && nbytes > sizeof(msg.data)) nbytes = sizeof(msg.data);
                    const char* src = msg.shm_id ? (client_page ? client_page + msg.shm_offset : nullptr) : msg.data;
                    if (!src) {
                        reply_status = abi::kErrInval;
                    } else {
                        const size_t off = f.append ? n.size : static_cast<size_t>(msg.file_offset);
                        if (!ensure_capacity(n, off + nbytes)) {
                            reply_status = abi::kErrNoMem;
                        } else {
                            if (nbytes) {
                                __builtin_memcpy(n.data + off, src, nbytes);
                                n.mtime = now(ring);
                            }
                            if (off + nbytes > n.size) n.size = off + nbytes;
                            reply_status = static_cast<int32_t>(nbytes);
                            // Fault-injection hook for watchdog crash-recovery testing on /tmp/note.
                            if (n.is_note && n.size == 9u &&
                                usr::str_eq(reinterpret_cast<const char*>(n.data), n.size, "__CRASH__")) {
                                volatile uint32_t* bad = reinterpret_cast<volatile uint32_t*>(0x4);
                                *bad = 0xDEADu;
                            }
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            usr::IpcPathView pv(ring, msg);
            uint32_t parent = 0u;
            const char* leaf = nullptr;
            size_t leaf_len = 0u;
            if (!pv.ok() || !resolve_parent(pv.data(), pv.len(), parent, leaf, leaf_len)) {
                reply_status = abi::kErrNoEnt;
            } else if (dir_lookup(parent, leaf, leaf_len) != 0u) {
                reply_status = abi::kErrExists;
            } else {
                reply_status = create_node(ring, parent, leaf, leaf_len, true) ? abi::kErrOk : abi::kErrNoMem;
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok()) {
                reply_status = abi::kErrInval;
            } else {
                const uint32_t ino = resolve_path(pv.data(), pv.len());
                if (ino <= 1u) {
                    reply_status = ino == 1u ? abi::kErrPerm : abi::kErrNoEnt;
                } else if (g_nodes[ino - 1u].is_dir && dir_has_children(ino)) {
                    reply_status = abi::kErrBusy;
                } else {
                    g_nodes[g_nodes[ino - 1u].parent - 1u].mtime = now(ring);
                    free_node(ino);
                    reply_status = abi::kErrOk;
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            usr::IpcPathView pv(ring, msg);
            const char* s = pv.ok() ? pv.data() : nullptr;
            const size_t slen = pv.ok() ? msg.len : 0u;
            const char* d = (s && msg.shm_offset > 0u) ? (s + slen + 1u) : nullptr;
            const size_t dlen = d ? msg.shm_offset : 0u;
            uint32_t sp = 0u, dp = 0u;
            const char *sleaf = nullptr, *dleaf = nullptr;
            size_t sleaf_len = 0u, dleaf_len = 0u;
            if (!s || !d || !resolve_parent(s, slen, sp, sleaf, sleaf_len) ||
                !resolve_parent(d, dlen, dp, dleaf, dleaf_len)) {
                reply_status = abi::kErrNoEnt;
            } else {
                const uint32_t ino = dir_lookup(sp, sleaf, sleaf_len);
                if (ino <= 1u) {
                    reply_status = abi::kErrNoEnt;
                } else if (g_nodes[ino - 1u].is_dir && is_ancestor(ino, dp)) {
                    reply_status = abi::kErrInval;
                } else {
                    const uint32_t dst_ino = dir_lookup(dp, dleaf, dleaf_len);
                    if (dst_ino == ino) {
                        reply_status = abi::kErrOk;
                    } else if (dst_ino != 0u && g_nodes[dst_ino - 1u].is_dir && dir_has_children(dst_ino)) {
                        reply_status = abi::kErrBusy;
                    } else if (dleaf_len >= kNameMax) {
                        reply_status = abi::kErrInval;
                    } else {
                        if (dst_ino != 0u) free_node(dst_ino);
                        Node& n = g_nodes[ino - 1u];
                        g_nodes[sp - 1u].mtime = g_nodes[dp - 1u].mtime = now(ring);
                        n.parent = dp;
                        n.name_len = static_cast<uint32_t>(dleaf_len);
                        for (size_t k = 0; k < dleaf_len; ++k) n.name[k] = dleaf[k];
                        n.name[dleaf_len] = '\0';
                        reply_status = abi::kErrOk;
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            const uint32_t ino = msg.fid != 0u
                ? (g_fids.open(msg.fid) ? g_fids[msg.fid - 1u].ino : 0u)
                : (pv.ok() ? resolve_path(pv.data(), pv.len()) : 0u);
            if (ino == 0u || !g_nodes[ino - 1u].used) {
                reply_status = abi::kErrNoEnt;
            } else {
                const Node& n = g_nodes[ino - 1u];
                const uint32_t kind = n.is_dir ? 2u : 1u;
                const uint32_t size = static_cast<uint32_t>(n.size);
                mtime = &n.mtime;
                stat_high = size >> 28;
                abi::StatInfo st{};
                st.size = size;
                st.kind = kind;
                if (!is_path_shm && msg.shm_id != 0u) {
                    if (msg.shm_offset > 4096u || sizeof(abi::StatInfo) > 4096u - msg.shm_offset || !client_page) {
                        reply_status = abi::kErrInval;
                    } else {
                        __builtin_memcpy(client_page + msg.shm_offset, &st, sizeof(st));
                        reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
                    }
                } else {
                    reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
                }
            }
        } else {
            reply_status = abi::kErrNotImpl;
        }

        auto reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_status), 104);
        if (mtime) {
            reply.aux[0] = abi::kReplyStat;
            reply.aux[1] = stat_high | abi::kReplyStatMtime;
            reply.offset = mtime->sec;
            reply.len = mtime->nsec;
        }
        usr::ring_call(ring, reply);
    }
}
