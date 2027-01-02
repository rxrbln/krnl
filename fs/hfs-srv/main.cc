// Apple HFS/HFS+ filesystem server
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fs_space.h"
#include "common/lru_cache.h"
#include "common/blk_link.h"
#include "common/mount_args.h"
#include "abi/endian.h"
#include "abi/ring.h"
#include "abi/utf8.h"
#include "fs/compose.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/ring_client.h"
#include "common/stat_reply.h"

// Read-only HFS+ / HFSX (Mac OS Extended) filesystem server mounted at /hfs.
// Parses big-endian HFS+ Volume Header ("H+"/"HX"), Catalog B-Tree Header & Leaf nodes,
// UTF-16BE filenames, folder/file records, and 8-extent data forks.
// Supports batched linked IPC (op_flags=3) and auto-probes /dev/blk0p1..p16 + /dev/blk0.

namespace {

constexpr uint32_t kHfsRootCnid   = 2u;

using usr::map_client_shm;

struct HfsExtent {
    uint32_t start_block;
    uint32_t block_count;
};

struct HfsState {
    int32_t   blk_fd = -1;
    uint32_t  blk_shm_id = 0;
    uint32_t  max_sectors = 0;
    uint64_t  window_lba = 0;
    uint32_t  window_sectors = 0;
    uint8_t*  blk_shm = nullptr;
    usr::BlkLink link;
    bool      mounted = false;
    uint32_t  block_size = 4096u;
    uint32_t  total_blocks = 0u;
    uint32_t  free_blocks = 0u;
    HfsExtent cat_extents[8]{};
    uint64_t  cat_size = 0u;
    uint32_t  cat_root = 0u;
    uint16_t  cat_node_size = 4096u;
};

HfsState g_hfs{};
usr::BlockLruCache g_nodes; // of the catalog

bool blk_read_sectors(abi::IoRing&, uint32_t lba, uint32_t count, uint8_t* out) {
    if (g_hfs.blk_fd < 0 || !g_hfs.blk_shm) return false;
    uint32_t limit = g_hfs.max_sectors;
    uint32_t done = 0;
    while (done < count) {
        const uint64_t at = static_cast<uint64_t>(lba) + done;
        const uint32_t left = count - done;
        // The read-only volume can serve overlapping reads from the last transfer.
        if (at >= g_hfs.window_lba && at - g_hfs.window_lba < g_hfs.window_sectors) {
            const uint32_t offset = static_cast<uint32_t>(at - g_hfs.window_lba);
            const uint32_t available = g_hfs.window_sectors - offset;
            const uint32_t n = left < available ? left : available;
            __builtin_memcpy(out + done * 512u, g_hfs.blk_shm + offset * 512u, n * 512u);
            done += n;
            continue;
        }
        const uint32_t chunk = left < limit ? left : limit;
        abi::Sqe sqe = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(g_hfs.blk_fd),
                                     0, chunk * 512u, 0, 120);
        sqe.flags = abi::kSqeFlagShm;
        sqe.aux[0] = g_hfs.blk_shm_id;
        sqe.aux[1] = at << 9;
        g_hfs.window_sectors = 0;
        if (g_hfs.link.io(sqe, nullptr) != static_cast<int32_t>(chunk * 512u)) {
            if (chunk <= 8) return false;
            limit = 8; // Retry with the original 4 KiB requests.
            continue;
        }
        g_hfs.window_lba = at;
        g_hfs.window_sectors = chunk;
    }
    return true;
}

bool read_fork_bytes(abi::IoRing& ring, const HfsExtent extents[8], uint64_t fork_size,
                     uint64_t offset, uint8_t* out, size_t len, size_t* got_out) {
    *got_out = 0;
    if (offset >= fork_size || len == 0) return true;
    size_t want = len;
    if (want > fork_size - offset) want = static_cast<size_t>(fork_size - offset);
    const uint32_t bsz = g_hfs.block_size;
    const uint32_t blk_shift = static_cast<uint32_t>(__builtin_ctz(bsz));
    const uint32_t spb = bsz >> 9;
    size_t pos = 0;
    while (pos < want) {
        const uint64_t cur = offset + pos;
        const uint32_t log_blk = static_cast<uint32_t>(cur >> blk_shift);
        const uint32_t blk_off = static_cast<uint32_t>(cur & (bsz - 1u));
        // Map logical block through the 8 inline HFS+ extents.
        uint64_t acc = 0, phys_blk = 0;
        uint64_t run = 0; // bytes from cur to the end of its extent
        for (int e = 0; e < 8 && extents[e].block_count != 0; ++e) {
            const uint64_t next_acc = acc + extents[e].block_count;
            if (static_cast<uint64_t>(log_blk) < next_acc) {
                phys_blk = static_cast<uint64_t>(extents[e].start_block) + (static_cast<uint64_t>(log_blk) - acc);
                run = (next_acc << blk_shift) - cur;
                break;
            }
            acc = next_acc;
        }
        if (run == 0 || phys_blk > (~uint64_t{0} - blk_off / 512u) / spb) break;
        const uint64_t lba64 = phys_blk * spb + blk_off / 512u;
        if (lba64 > UINT32_MAX) break;
        const uint32_t lba = static_cast<uint32_t>(lba64);
        const uint32_t sec_off = blk_off % 512u;
        size_t take = want - pos < run ? want - pos : static_cast<size_t>(run);
        if (sec_off == 0 && take >= 512u) {
            take &= ~size_t{511};
            if (!blk_read_sectors(ring, lba, static_cast<uint32_t>(take / 512u), out + pos)) return false;
        } else {
            uint8_t sec[512];
            if (!blk_read_sectors(ring, lba, 1u, sec)) return false;
            if (take > 512u - sec_off) take = 512u - sec_off;
            __builtin_memcpy(out + pos, sec + sec_off, take);
        }
        pos += take;
    }
    *got_out = pos;
    return pos > 0; // the ninth extent and later are in a file that is not read yet
}

bool read_cat_node(abi::IoRing& ring, uint32_t node_idx, uint8_t* out) {
    size_t got = 0;
    const uint64_t off = static_cast<uint64_t>(node_idx) * g_hfs.cat_node_size;
    return read_fork_bytes(ring, g_hfs.cat_extents, g_hfs.cat_size, off, out, g_hfs.cat_node_size, &got) &&
           got == g_hfs.cat_node_size;
}

// A node of the catalog, valid until the next call
const uint8_t* cat_node(abi::IoRing& ring, uint32_t idx) {
    const uint32_t known = g_nodes.lookup(idx);
    if (known != usr::kCacheNil) return g_nodes.slot_data(known);
    const uint32_t slot = g_nodes.insert_or_acquire(idx, [](uint64_t, uint8_t*) { return true; });
    if (slot == usr::kCacheNil) return nullptr;
    if (read_cat_node(ring, idx, g_nodes.slot_data(slot))) return g_nodes.slot_data(slot);
    g_nodes.invalidate(idx);
    return nullptr;
}

bool probe_hfs_dev(abi::IoRing& ring, int32_t fd) {
    auto close_fd = [&](int32_t f) {
        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(f), 0, 0, 0, 121));
    };
    if (fd < 0) return false;
    g_hfs.blk_fd = fd;
    uint8_t vh[512]{};
    if (!blk_read_sectors(ring, 2u, 1u, vh)) { // Volume Header at byte offset 1024 (LBA 2)
        close_fd(fd);
        g_hfs.blk_fd = -1;
        return false;
    }
    const uint16_t sig = abi::rd_be16(vh);
    if (sig != 0x482Bu && sig != 0x4858u) { // "H+" or "HX"
        close_fd(fd);
        g_hfs.blk_fd = -1;
        return false;
    }
    const uint32_t bsz = abi::rd_be32(vh + 40);
    if (bsz < 512u || bsz > 65536u || (bsz & (bsz - 1u)) != 0u) {
        close_fd(fd);
        g_hfs.blk_fd = -1;
        return false;
    }
    g_hfs.block_size = bsz;
    g_hfs.total_blocks = abi::rd_be32(vh + 44);
    g_hfs.free_blocks = abi::rd_be32(vh + 48);
    // Catalog file fork descriptor at byte offset 272 in Volume Header.
    g_hfs.cat_size = abi::rd_be64(vh + 272);
    for (int i = 0; i < 8; ++i) {
        g_hfs.cat_extents[i].start_block = abi::rd_be32(vh + 272 + 16 + i * 8);
        g_hfs.cat_extents[i].block_count = abi::rd_be32(vh + 272 + 16 + i * 8 + 4);
    }
    // Read Catalog B-Tree Header Node (node 0, first 512 bytes suffice for BTNodeDescriptor + BTHeaderRec).
    uint8_t hdr[512]{};
    size_t got = 0;
    if (!read_fork_bytes(ring, g_hfs.cat_extents, g_hfs.cat_size, 0, hdr, 512u, &got) || got < 120u) {
        close_fd(fd);
        g_hfs.blk_fd = -1;
        return false;
    }
    if (hdr[8] != 1u) { // kBTHeaderNode == 1
        close_fd(fd);
        g_hfs.blk_fd = -1;
        return false;
    }
    g_hfs.cat_root = abi::rd_be32(hdr + 14 + 2);
    g_hfs.cat_node_size  = abi::rd_be16(hdr + 14 + 18);
    if (g_hfs.cat_node_size < 512u || g_hfs.cat_node_size > 32768u ||
        !g_nodes.init_scaled(ring, g_hfs.cat_node_size, 1, 128u << 10, 4u << 20)) {
        close_fd(fd);
        g_hfs.blk_fd = -1;
        return false;
    }
    g_hfs.mounted = true;
    return true;
}

// A name in UTF-8, composed as it is typed: letters and marks are stored apart
void name_text(const uint8_t* key, uint32_t chars, usr::Vec<char>& out) {
    out.clear();
    utf8::Composer text([&](uint32_t c) {
        char b[utf8::kMostBytes];
        (void)out.append(b, utf8::encode(c == '/' ? ':' : c, b)); // the Finder shows the ":" of paths as "/", and stores that
    });
    utf8::from_utf16(chars, [&](size_t i) { return uint32_t{abi::rd_be16(key + i * 2u)}; }, [&](uint32_t c) { text.feed(c); });
    text.flush();
}

struct HfsNode {
    bool      valid = false;
    bool      is_dir = false;
    bool      is_link = false;
    uint32_t  cnid = 0;
    uint32_t  atime = 0, mtime = 0, ctime = 0;
    uint64_t  size = 0;
    usr::Owner owner{}; // the default without a mode, as from Mac OS 9
    HfsExtent extents[8]{};
};

// Seconds since 1904
uint32_t read_time(const uint8_t* p) {
    constexpr uint32_t k1970 = 2082844800u;
    const uint32_t t = abi::rd_be32(p);
    return t > k1970 ? t - k1970 : 0u;
}

// What HFSPlusCatalogFolder and HFSPlusCatalogFile have in common: dates and HFSPlusBSDInfo
void read_attributes(const uint8_t* p, HfsNode& out) {
    out.mtime = read_time(p + 16);
    out.ctime = read_time(p + 20);
    out.atime = read_time(p + 24);
    const uint16_t mode = abi::rd_be16(p + 42);
    if (mode != 0) out.owner = {abi::rd_be32(p + 32), abi::rd_be32(p + 36), static_cast<uint16_t>(mode & 07777u)};
    out.is_link = !out.is_dir && (mode & 0170000u) == 0120000u;
}

// Calls visit(key, key length in characters, data, size of the data, type) for each folder and file in a folder until it returns
// true. The catalog is sorted by the ID of the parent. Returns false if it cannot be read.
template <class Visit> bool each_child(abi::IoRing& ring, uint32_t parent, Visit&& visit) {
    const uint32_t size = g_hfs.cat_node_size;
    const uint64_t max_nodes = g_hfs.cat_size / size + 1u;
    uint32_t left = max_nodes > 65536u ? 65536u : static_cast<uint32_t>(max_nodes); // a damaged catalog may have loops
    for (uint32_t node = g_hfs.cat_root; node != 0u; --left) {
        if (left == 0u) return false;
        const uint8_t* const at = cat_node(ring, node);
        if (!at) return false;
        const int8_t kind = static_cast<int8_t>(at[8]);
        const uint32_t nrecs = abi::rd_be16(at + 10);
        if ((kind != 0 && kind != -1) || 14u + 2u * nrecs > size) return false; // index and leaf nodes
        uint32_t down = 0;
        node = abi::rd_be32(at);
        for (uint32_t r = 0; r < nrecs; ++r) {
            const uint32_t off = abi::rd_be16(at + size - 2u * (r + 1u));
            if (off + 8u > size) return false;
            const uint8_t* const key = at + off;
            const uint32_t id = abi::rd_be32(key + 2), chars = abi::rd_be16(key + 6), data = off + 2u + abi::rd_be16(key);
            if (off + 8u + chars * 2u > size || data + 4u > size) return false;
            if (kind == 0) { // the last child that starts before the folder has its first record
                if (r == 0 || id < parent) down = abi::rd_be32(at + data);
                continue;
            }
            if (id > parent) return true;
            const uint16_t type = abi::rd_be16(at + data);
            if (id == parent && chars != 0 && (type == 1u || type == 2u) && visit(key + 8, chars, at + data, size - data, type)) return true;
        }
        if (kind == 0) node = down;
    }
    return true;
}

int32_t lookup_child(abi::IoRing& ring, uint32_t parent_cnid, const char* name, size_t nlen, HfsNode* out) {
    bool bad = false;
    usr::Vec<char> text, wanted;
    utf8::Composer composed([&](uint32_t c) {
        char b[utf8::kMostBytes];
        (void)wanted.append(b, utf8::encode(c, b));
    });
    utf8::decode(name, nlen, [&](uint32_t c) { composed.feed(c); });
    composed.flush();
    const bool ok = each_child(ring, parent_cnid, [&](const uint8_t* key, uint32_t chars, const uint8_t* data, uint32_t room, uint16_t type) {
        name_text(key, chars, text);
        if (text.size() != wanted.size() || __builtin_memcmp(text.data(), wanted.data(), wanted.size()) != 0) return false;
        const bool is_dir = type == 1u;
        bad = room < (is_dir ? 48u : 168u);
        if (bad) return true;
        *out = HfsNode{};
        out->valid = true;
        out->is_dir = is_dir;
        out->cnid = abi::rd_be32(data + 8);
        read_attributes(data, *out);
        if (is_dir) return true;
        out->size = abi::rd_be64(data + 88);
        for (int e = 0; e < 8; ++e) out->extents[e] = {abi::rd_be32(data + 104 + e * 8), abi::rd_be32(data + 104 + e * 8 + 4)};
        return true;
    });
    if (!ok || bad) return abi::kErrIo;
    return out->valid ? abi::kErrOk : abi::kErrNoEnt;
}

// The file system as usr::walk() sees it
struct Tree {
    using Node = HfsNode;
    abi::IoRing& ring;

    Node root() const {
        Node n;
        n.valid = n.is_dir = true;
        n.cnid = kHfsRootCnid;
        return n;
    }
    static bool same(const Node& a, const Node& b) { return a.cnid == b.cnid; }
    static bool is_dir(const Node& n) { return n.is_dir; }
    static usr::Owner owner(const Node& n) { return n.owner; }
    int32_t lookup(const Node& dir, const char* name, size_t len, Node& out) const {
        return lookup_child(ring, dir.cnid, name, len, &out);
    }
    static bool is_link(const Node& n) { return n.is_link; }
    bool read_link(const Node& n, usr::Vec<char>& out) const {
        size_t got = 0;
        return n.size < abi::kPathMax && out.resize(static_cast<size_t>(n.size)) &&
               read_fork_bytes(ring, n.extents, n.size, 0, reinterpret_cast<uint8_t*>(out.data()), out.size(), &got) && got == out.size();
    }
    static void attributes(const Node& n, abi::FileAttributes& a) {
        const uint32_t size = static_cast<uint32_t>(n.size > UINT32_MAX ? UINT32_MAX : n.size);
        a = {.inode = n.cnid, .mode = n.is_dir ? 0040000u : n.is_link ? 0120000u : 0100000u, .size = size,
             .blocks = size / 512u + (size % 512u != 0), .block_size = g_hfs.block_size, .links = 1, .uid = 0, .gid = 0,
             .atime = n.atime, .mtime = n.mtime, .ctime = n.ctime};
    }
};

bool list_dir(abi::IoRing& ring, uint32_t dir_cnid, usr::DirText& out) {
    usr::Vec<char> name;
    return each_child(ring, dir_cnid, [&](const uint8_t* key, uint32_t chars, const uint8_t*, uint32_t, uint16_t type) {
        name_text(key, chars, name);
        out.add(name.data(), name.size(), type == 1u);
        return false;
    });
}

void skip_mount(const char*& sub, size_t& len) {
    if (usr::starts_with(sub, len, "/hfs")) {
        sub += 4;
        len -= 4;
    }
    while (len > 0 && sub[0] == '/') { ++sub; --len; }
}

struct OpenFid {
    bool    used = false;
    bool    is_ctl = false;
    HfsNode node{};
};
usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

int32_t file_control(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const OpenFid* const file = msg.fid && g_fids.open(msg.fid) ? &g_fids[msg.fid - 1u] : nullptr;
    if (msg.fid && !file) return abi::kErrBadFd;
    if (file && file->is_ctl) return abi::kErrNotImpl;
    char* const page = map_client_shm(ring, static_cast<uint32_t>(msg.file_offset >> 32), 0, 4096);
    Tree tree{ring};
    return usr::read_only_control(tree, ring, msg, file ? &file->node : nullptr, page);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    // Transfer an extent in client-sized windows, down to one page on small machines.
    for (uint32_t bytes = usr::kClientShmWindow; bytes >= 4096; bytes /= 2) {
        const int32_t sid = usr::shm_create(ring, bytes);
        if (sid <= 0) continue;
        if (const uintptr_t va = usr::shm_map(ring, sid, bytes)) {
            g_hfs.blk_shm_id = sid;
            g_hfs.blk_shm = reinterpret_cast<uint8_t*>(va);
            g_hfs.max_sectors = bytes / 512;
            break;
        }
        usr::shm_unmap(ring, sid);
    }

    // Serves nothing but the volume that mount names.
    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/hfs";
    char dev_path[usr::kDevicePath]{};
    const int32_t dev = args.open(ring, &dev_path);
    if (dev < 0 || !g_hfs.link.init(ring, dev_path, args.open_flags(), dev) || !probe_hfs_dev(ring, dev)) usr::exit(ring, 1);

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)), abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFsSpace | abi::kServeFileControl | abi::kServeReadOnly, 20);
    usr::set_serve_fstype(serve, "hfsplus");
    const int32_t ep = usr::ring_call(ring, serve);
    (void)ep;

    abi::IpcMsg msg{};
    abi::Sqe reply{};
    bool has_reply = false;
    for (;;) {
        const int32_t r = usr::ipc_reply_and_recv(ring, abi::kIpcRecvAny, &msg, has_reply ? &reply : nullptr);
        has_reply = false;
        if (r <= 0) continue;

        const bool is_link = (msg.reserved & abi::kIpcFlagLink) != 0u;
        const bool use_last = (msg.reserved & abi::kIpcFlagLastFid) != 0u;
        usr::ClientChain none{};
        usr::ClientChain* known = g_chains.get(msg.client_id);
        usr::ClientChain& ch = known ? *known : none;
        uint32_t fid = use_last ? ch.fid : msg.fid;
        int32_t rc = abi::kErrOk;
        usr::StatReply stat;

        if (use_last && ch.err < 0) {
            rc = ch.err;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok()) {
                rc = abi::kErrInval;
            } else if (usr::is_fs_space(pv)) {
                rc = usr::open_fs_space(msg.file_offset);
            } else {
            const char* sub = pv.data();
            size_t slen = pv.len();
            skip_mount(sub, slen);
            const int32_t slot = g_fids.free_slot();
            if (slot < 0) {
                rc = abi::kErrNoMem;
            } else if (usr::str_eq(sub, slen, ".ctl")) {
                g_fids[slot] = OpenFid{true, true, HfsNode{}};
                rc = slot + 1;
            } else if (!g_hfs.mounted) {
                rc = abi::kErrNoEnt;
            } else {
                HfsNode node{};
                Tree tree{ring};
                rc = usr::open_read_only(tree, usr::Client(ring, msg), sub, slen, msg.file_offset, node);
                if (rc == abi::kErrOk) g_fids[slot] = OpenFid{true, false, node}, rc = slot + 1;
            }
            }
            if (is_link) {
                if (rc >= 0) { ch.fid = static_cast<uint32_t>(rc); ch.err = 0; }
                else { ch.fid = 0; ch.err = rc; }
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            if (fid == usr::kFsSpaceFid) {
                const bool valid = msg.shm_id && msg.shm_offset <= 4096u &&
                                   msg.len <= 4096u - msg.shm_offset;
                char* dst = valid ? map_client_shm(ring, msg.shm_id) : nullptr;
                rc = usr::read_fs_space(msg, dst,
                    {.blocks = g_hfs.total_blocks, .free_blocks = g_hfs.free_blocks,
                     .available_blocks = g_hfs.free_blocks, .block_size = g_hfs.block_size}, args.dev);
            } else if (!g_fids.open(fid)) {
                rc = abi::kErrBadFd;
            } else if (msg.len == 0) {
                rc = 0;
            } else if (msg.shm_id == 0) {
                rc = abi::kErrInval;
            } else {
                char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                if (!dst) {
                    rc = abi::kErrInval;
                } else if (g_fids[fid - 1].is_ctl) {
                    char info[96];
                    const size_t p = usr::fmt_buf(info, "hfs+ bsz=%u blocks=%u\n",
                                                  g_hfs.block_size, g_hfs.total_blocks);
                    size_t n = (msg.file_offset < p) ? (p - msg.file_offset) : 0u;
                    if (n > msg.len) n = msg.len;
                    for (size_t i = 0; i < n; ++i) dst[msg.shm_offset + i] = info[msg.file_offset + i];
                    rc = static_cast<int32_t>(n);
                } else if (g_fids[fid - 1].node.is_dir) {
                    rc = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                        return list_dir(ring, g_fids[fid - 1].node.cnid, out) ? abi::kErrOk : abi::kErrIo;
                    });
                } else {
                    size_t got = 0;
                    if (read_fork_bytes(ring, g_fids[fid - 1].node.extents, g_fids[fid - 1].node.size,
                                        msg.file_offset, reinterpret_cast<uint8_t*>(dst + msg.shm_offset),
                                        msg.len, &got)) {
                        rc = static_cast<int32_t>(got);
                    } else {
                        rc = abi::kErrIo;
                    }
                }
            }
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            HfsNode node{};
            bool found = g_fids.open(msg.fid), is_ctl = false;
            if (found) {
                node = g_fids[msg.fid - 1].node;
                is_ctl = g_fids[msg.fid - 1].is_ctl;
            } else if (msg.fid == 0 && pv.ok() && g_hfs.mounted) {
                const char* sub = pv.data();
                size_t slen = pv.len();
                skip_mount(sub, slen);
                Tree tree{ring};
                usr::Walked<HfsNode> w;
                rc = usr::walk(tree, usr::Client(ring, msg), sub, slen, !(msg.file_offset & abi::kStatNoFollow), w);
                node = w.node;
                found = rc == abi::kErrOk;
            }
            if (found) rc = stat.status(is_ctl ? 4u : node.is_dir ? 2u : node.is_link ? 3u : 1u, is_ctl || node.is_dir ? 0u : node.size);
            else if (rc >= 0) rc = abi::kErrNoEnt;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            g_fids.close(fid);
            rc = abi::kErrOk;
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            rc = file_control(ring, msg);
        } else if (msg.op == static_cast<uint32_t>(abi::OpCode::kMkdir) || msg.op == static_cast<uint32_t>(abi::OpCode::kUnlink) ||
                   msg.op == static_cast<uint32_t>(abi::OpCode::kRename) || msg.op == static_cast<uint32_t>(abi::OpCode::kLink)) {
            Tree tree{ring};
            rc = usr::refuse_change<HfsNode>(tree, ring, msg);
        } else {
            rc = abi::kErrPerm; // Read-only HFS+ server
        }

        if (!is_link) { ch.fid = 0; ch.err = 0; }
        has_reply = true;
        reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(rc), 240);
        stat.put(reply);
        usr::reply_link(reply);
    }
}
