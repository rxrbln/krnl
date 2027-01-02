// ISO 9660 CD-ROM filesystem server with Rock Ridge support
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fs_space.h"
#include "common/blk_link.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/ring_client.h"
#include "common/stat_reply.h"
#include "abi/calendar.h"
#include "abi/endian.h"

namespace {

using abi::rd_le16;
using abi::rd_le32;

using usr::map_client_shm;

char to_upper(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

bool name_eq(const char* a, size_t alen, const char* b, size_t blen, bool case_insensitive) {
    if (alen != blen) return false;
    for (size_t i = 0; i < alen; ++i) {
        const char ca = case_insensitive ? to_upper(a[i]) : a[i];
        const char cb = case_insensitive ? to_upper(b[i]) : b[i];
        if (ca != cb) return false;
    }
    return true;
}

struct IsoEntry {
    uint32_t extent_lba = 0;
    uint32_t data_len = 0;
    uint32_t rec_lba = 0, rec_off = 0; // of its directory record
    uint32_t type = 0;                 // S_IFMT part of the mode
    uint32_t links = 1;
    uint32_t mtime = 0, atime = 0, ctime = 0;
    bool     is_dir = false;
    usr::Owner owner{0, 0, 0555}; // without Rock Ridge

    uint32_t inode() const { return is_dir ? extent_lba << 6 : rec_lba << 6 | rec_off >> 5; }
};

constexpr uint32_t kTypeMask = 0170000, kTypeDir = 0040000, kTypeFile = 0100000, kTypeLink = 0120000;

struct Iso9660Fs {
    using Node = IsoEntry;

    abi::IoRing* ring;
    int32_t  blk_fd;
    usr::BlkLink link;
    uint32_t shm_id;
    char*    shm_buf;

    uint32_t blocks;
    uint32_t block_size; // 2048
    uint32_t sec_per_blk;
    IsoEntry top;
    uint32_t su_skip; // unused bytes in front of the Rock Ridge entries
    bool     mounted;
    usr::Vec<char> name, target; // of the last record that decode() read

    // Directory records and partial reads keep their own slots ahead of the file window.
    static constexpr size_t kCacheSlots = 8;
    uint32_t cache_lba[kCacheSlots];
    uint32_t cache_age[kCacheSlots];
    bool     cache_valid[kCacheSlots];
    uint32_t cache_clock;

    static constexpr uint32_t kCacheBytes = kCacheSlots * 2048;
    uint32_t window_bytes = 0;
    uint32_t window_lba = 0, window_blocks = 0;

    int32_t read_blocks(uint32_t lba, uint32_t at, uint32_t bytes) {
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, bytes, 0, 300);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = shm_id;
        sq.offset = at;
        sq.aux[1] = static_cast<uint64_t>(lba) << 11;
        return link.io(sq, nullptr);
    }

    const uint8_t* read_lba(uint32_t lba) {
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (cache_valid[i] && cache_lba[i] == lba) {
                cache_age[i] = ++cache_clock;
                return reinterpret_cast<const uint8_t*>(shm_buf) + i * 2048u;
            }
        }
        size_t victim = 0;
        uint32_t oldest = 0xFFFFFFFFu;
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (!cache_valid[i]) { victim = i; break; }
            if (cache_age[i] < oldest) { oldest = cache_age[i]; victim = i; }
        }
        const uint32_t at = static_cast<uint32_t>(victim) * 2048u;
        cache_valid[victim] = false;
        const int32_t r = read_blocks(lba, at, 2048);
        if (r <= 0) return nullptr;
        if (r < 2048) __builtin_memset(shm_buf + at + r, 0, static_cast<size_t>(2048 - r)); // the image ends in this block
        cache_valid[victim] = true;
        cache_lba[victim] = lba;
        cache_age[victim] = ++cache_clock;
        return reinterpret_cast<const uint8_t*>(shm_buf) + victim * 2048u;
    }

    bool probe_and_mount(int32_t fd) {
        blk_fd = fd;
        for (size_t i = 0; i < kCacheSlots; ++i) cache_valid[i] = false;
        for (uint32_t lba = 16; lba < 32; ++lba) {
            const uint8_t* vd = read_lba(lba);
            if (!vd) return false;
            if (!usr::starts_with(vd + 1, "CD001")) return false;
            if (vd[0] == 255u) return false; // Volume Descriptor Set Terminator
            if (vd[0] == 1u && vd[6] == 1u) {
                const uint16_t lbs = rd_le16(vd + 128);
                if (lbs != 2048u) return false;
                block_size = lbs;
                blocks = rd_le32(vd + 80);
                sec_per_blk = lbs / 512u;
                const uint8_t* rrec = vd + 156;
                const uint64_t root_lba = static_cast<uint64_t>(rd_le32(rrec + 2)) + rrec[1];
                if (root_lba > UINT32_MAX) return false;
                top.extent_lba = static_cast<uint32_t>(root_lba);
                top.data_len   = rd_le32(rrec + 10);
                top.is_dir     = true;
                // The first record of the root describes itself, and where the Rock Ridge entries start.
                mounted = each_record(top, [&](const uint8_t* rec, uint32_t rec_lba, uint32_t rec_off) {
                    uint32_t su = system_use(rec);
                    if (su + 21u <= rec[0] && rec[su + 6u] == 'X' && rec[su + 7u] == 'A') su += 14u; // CD-ROM XA attributes
                    if (su + 7u <= rec[0] && rec[su] == 'S' && rec[su + 1u] == 'P' && rec[su + 4u] == 0xBEu && rec[su + 5u] == 0xEFu) su_skip = rec[su + 6u];
                    return decode(rec, rec_lba, rec_off, top) ? 1 : -1;
                }) > 0;
                return mounted;
            }
        }
        return false;
    }

    static uint32_t system_use(const uint8_t* rec) { return 33u + rec[32] + ((rec[32] & 1u) ? 0u : 1u); }

    // Calls visit(record, block, offset) for each directory record until it returns other than 0, and returns that.
    // 0 at the end, -1 if the directory cannot be read.
    template <class Visit> int each_record(const IsoEntry& dir, Visit&& visit) {
        constexpr uint64_t kMaxIsoDirBytes = 16ULL * 1024u * 1024u;
        const uint64_t dir_lim = dir.data_len < kMaxIsoDirBytes ? dir.data_len : kMaxIsoDirBytes;
        for (uint64_t at = 0; at < dir_lim; at += 2048u) {
            const uint64_t lba64 = static_cast<uint64_t>(dir.extent_lba) + (at / 2048u);
            if (lba64 > UINT32_MAX) return -1;
            const uint32_t lba = static_cast<uint32_t>(lba64);
            const uint32_t lim = dir_lim - at < 2048u ? static_cast<uint32_t>(dir_lim - at) : 2048u;
            for (uint32_t off = 0; off < lim;) {
                const uint8_t* const blk = read_lba(lba); // may have left the cache since the last record
                if (!blk) return -1;
                const uint32_t len = blk[off];
                if (len == 0) break; // records do not cross blocks
                if (len < 34u || off + len > lim || 33u + blk[off + 32u] > len) return -1;
                uint8_t rec[255];
                __builtin_memcpy(rec, blk + off, len);
                if (const int r = visit(rec, lba, off)) return r;
                off += len;
            }
        }
        return 0;
    }

    // The 7 byte date of records and TF entries, with the time zone in quarters of an hour
    static uint32_t short_time(const uint8_t* p) {
        const int64_t t = static_cast<int64_t>(abi::civil_to_unix(1900u + p[0], p[1], p[2], p[3], p[4], p[5])) - static_cast<int8_t>(p[6]) * 900;
        return t > 0 ? static_cast<uint32_t>(t) : 0u;
    }
    // The 17 digit one
    static uint32_t long_time(const uint8_t* p) {
        auto digits = [&](size_t at, size_t n) {
            uint32_t v = 0;
            for (size_t i = at; i < at + n; ++i) v = v * 10u + (p[i] - '0');
            return v;
        };
        const int64_t t = static_cast<int64_t>(abi::civil_to_unix(digits(0, 4), digits(4, 2), digits(6, 2), digits(8, 2), digits(10, 2), digits(12, 2))) -
                          static_cast<int8_t>(p[16]) * 900;
        return t > 0 ? static_cast<uint32_t>(t) : 0u;
    }

    // One Rock Ridge entry of n bytes
    void rock_entry(const uint8_t* p, uint32_t n, IsoEntry& e, bool& in_part) {
        auto is = [&](char a, char b) { return p[0] == static_cast<uint8_t>(a) && p[1] == static_cast<uint8_t>(b); };
        if (is('N', 'M') && n > 5u && (p[4] & 6u) == 0) { // not "." or ".."
            (void)name.append(reinterpret_cast<const char*>(p + 5), n - 5u);
        } else if (is('P', 'X') && n >= 36u) {
            const uint32_t mode = rd_le32(p + 4);
            e.type = mode & kTypeMask;
            e.links = rd_le32(p + 12);
            e.owner = {rd_le32(p + 20), rd_le32(p + 28), static_cast<uint16_t>(mode & 07777u)};
        } else if (is('S', 'L') && n >= 5u) {
            for (uint32_t c = 5; c + 2u <= n && c + 2u + p[c + 1u] <= n; c += 2u + p[c + 1u]) {
                const uint8_t flags = p[c];
                if (!in_part && !target.empty() && target.back() != '/') (void)target.push('/');
                if (flags & 8u) (void)target.push('/');
                else if (flags & 4u) (void)target.append("..", 2);
                else if (flags & 2u) (void)target.push('.');
                else (void)target.append(reinterpret_cast<const char*>(p + c + 2u), p[c + 1u]);
                in_part = (flags & 1u) != 0; // the next one goes on with the same name
            }
        } else if (is('T', 'F') && n >= 5u) {
            const uint32_t size = (p[4] & 0x80u) ? 17u : 7u;
            for (uint32_t bit = 0, at = 5; bit < 7u; ++bit) {
                if (!(p[4] >> bit & 1u)) continue;
                if (at + size > n) break;
                const uint32_t t = size == 17u ? long_time(p + at) : short_time(p + at);
                if (bit == 1u) e.mtime = t;
                if (bit == 2u) e.atime = t;
                if (bit == 3u) e.ctime = t;
                at += size;
            }
        }
    }

    // Reads a directory record with all its Rock Ridge entries into e, name and target.
    bool decode(const uint8_t* rec, uint32_t rec_lba, uint32_t rec_off, IsoEntry& e) {
        e = IsoEntry{};
        name.clear();
        target.clear();
        e.rec_lba = rec_lba, e.rec_off = rec_off;
        e.extent_lba = rd_le32(rec + 2) + rec[1];
        e.data_len = rd_le32(rec + 10);
        e.is_dir = (rec[25] & 2u) != 0;
        e.mtime = e.atime = e.ctime = short_time(rec + 18);

        uint8_t more[2048];
        const uint8_t* area = rec;
        uint32_t at = system_use(rec) + su_skip, end = rec[0];
        bool in_part = false;
        constexpr uint32_t kMaxCeHops = 64u;
        for (uint32_t left = (blocks < kMaxCeHops ? blocks : kMaxCeHops) + 1u;; --left) { // a damaged disc may have loops
            uint32_t next_lba = 0, next_off = 0, next_len = 0;
            while (at + 4u <= end) {
                const uint8_t* const p = area + at;
                const uint32_t n = p[2];
                if (n < 4u || at + n > end || (p[0] == 'S' && p[1] == 'T')) break;
                if (p[0] == 'C' && p[1] == 'E' && n >= 28u) next_lba = rd_le32(p + 4), next_off = rd_le32(p + 12), next_len = rd_le32(p + 20);
                else rock_entry(p, n, e, in_part);
                at += n;
            }
            if (next_len == 0) break;
            if (left == 0 || next_off >= 2048u || next_len > 2048u - next_off) return false;
            const uint8_t* const blk = read_lba(next_lba);
            if (!blk) return false;
            __builtin_memcpy(more, blk + next_off, next_len);
            area = more, at = 0, end = next_len;
        }
        if (e.is_dir) e.type = kTypeDir;
        else if (e.type == 0 || e.type == kTypeDir) e.type = target.empty() ? kTypeFile : kTypeLink;
        if (e.type == kTypeLink) e.data_len = static_cast<uint32_t>(target.size());
        return !name.failed() && !target.failed();
    }

    // The ISO 9660 name without the version and a trailing "."
    static size_t iso_name_len(const uint8_t* rec) {
        size_t n = 0;
        while (n < rec[32] && rec[33u + n] != ';') ++n;
        return n > 0 && rec[33u + n - 1u] == '.' ? n - 1u : n;
    }
    static bool is_dots(const uint8_t* rec) { return rec[32] == 1u && rec[33] <= 1u; }

    // The file system as usr::walk() sees it
    const IsoEntry& root() const { return top; }
    static bool same(const IsoEntry& a, const IsoEntry& b) { return a.inode() == b.inode(); }
    static bool is_dir(const IsoEntry& e) { return e.is_dir; }
    static bool is_link(const IsoEntry& e) { return e.type == kTypeLink; }
    static usr::Owner owner(const IsoEntry& e) { return e.owner; }

    int32_t lookup(const IsoEntry& dir, const char* want, size_t len, IsoEntry& out) {
        const bool up = len == 2 && want[0] == '.' && want[1] == '.';
        const int found = each_record(dir, [&](const uint8_t* rec, uint32_t rec_lba, uint32_t rec_off) {
            if (is_dots(rec) && (!up || rec[33] != 1u)) return 0;
            if (!decode(rec, rec_lba, rec_off, out)) return -1;
            if (up) return is_dots(rec) ? 1 : 0;
            if (!name.empty()) return name_eq(name.data(), name.size(), want, len, false) ? 1 : 0;
            return name_eq(reinterpret_cast<const char*>(rec + 33), iso_name_len(rec), want, len, true) ? 1 : 0;
        });
        return found > 0 ? abi::kErrOk : found < 0 ? abi::kErrIo : abi::kErrNoEnt;
    }

    bool read_link(const IsoEntry& e, usr::Vec<char>& out) {
        const uint8_t* const blk = read_lba(e.rec_lba);
        if (!blk) return false;
        uint8_t rec[255];
        __builtin_memcpy(rec, blk + e.rec_off, blk[e.rec_off]);
        IsoEntry again;
        return decode(rec, e.rec_lba, e.rec_off, again) && out.copy_from(target);
    }

    void attributes(const IsoEntry& e, abi::FileAttributes& a) const {
        const uint32_t size = e.is_dir ? 0u : e.data_len;
        a = {.inode = e.inode(), .mode = e.type, .size = size, .blocks = size / 512u + (size % 512u != 0), .block_size = block_size,
             .links = e.links, .uid = 0, .gid = 0, .atime = e.atime, .mtime = e.mtime, .ctime = e.ctime};
    }

    bool list_dir(const IsoEntry& dir, usr::DirText& out) {
        return each_record(dir, [&](const uint8_t* rec, uint32_t rec_lba, uint32_t rec_off) {
            IsoEntry e;
            if (is_dots(rec)) return 0;
            if (!decode(rec, rec_lba, rec_off, e)) return -1;
            if (name.empty()) out.add(reinterpret_cast<const char*>(rec + 33), iso_name_len(rec), e.is_dir);
            else out.add(name.data(), name.size(), e.is_dir);
            return 0;
        }) == 0;
    }

    int32_t read_file(const IsoEntry& e, uint64_t offset, char* dst, size_t len) {
        if (offset >= e.data_len) return 0;
        if (len > e.data_len - offset) len = static_cast<size_t>(e.data_len - offset);
        uint32_t bulk = window_bytes;
        for (size_t done = 0; done < len;) {
            const uint64_t at = offset + done;
            const uint64_t block = e.extent_lba + at / 2048u;
            if (block > UINT32_MAX) return done ? static_cast<int32_t>(done) : abi::kErrIo;
            const uint32_t lba = static_cast<uint32_t>(block);
            const uint32_t from = static_cast<uint32_t>(at % 2048u);
            const size_t left = len - done;
            if (lba >= window_lba && lba - window_lba < window_blocks) {
                const uint32_t off = (lba - window_lba) * 2048 + from;
                const uint32_t available = window_blocks * 2048 - off;
                const size_t n = left < available ? left : available;
                __builtin_memcpy(dst + done, shm_buf + kCacheBytes + off, n);
                done += n;
                continue;
            }
            if (!from && bulk && left >= 4096) {
                const uint32_t n = left < bulk ? static_cast<uint32_t>(left) & ~2047u : bulk;
                window_blocks = 0;
                if (n / 2048 - 1 <= UINT32_MAX - lba && read_blocks(lba, kCacheBytes, n) == static_cast<int32_t>(n)) {
                    window_lba = lba;
                    window_blocks = n / 2048;
                    continue;
                }
                // Recover the readable prefix of a short image one block at a time.
                bulk = 0;
            }
            const size_t n = left < 2048u - from ? left : 2048u - from;
            const uint8_t* const blk = read_lba(lba);
            if (!blk) return done ? static_cast<int32_t>(done) : static_cast<int32_t>(abi::kErrIo);
            __builtin_memcpy(dst + done, blk + from, n);
            done += n;
        }
        return static_cast<int32_t>(len);
    }
};

struct OpenFid {
    bool used = false;
    IsoEntry ent;
};

usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

int32_t file_control(Iso9660Fs& fs, abi::IoRing& ring, const abi::IpcMsg& msg) {
    const OpenFid* const file = msg.fid && g_fids.open(msg.fid) ? &g_fids[msg.fid - 1u] : nullptr;
    if (msg.fid && !file) return abi::kErrBadFd;
    char* const page = map_client_shm(ring, static_cast<uint32_t>(msg.file_offset >> 32), 0, 4096);
    return usr::read_only_control(fs, ring, msg, file ? &file->ent : nullptr, page);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    static Iso9660Fs fs{};
    fs.ring = &ring;
    // Keep the original cache-only path when memory is tight.
    for (uint32_t extra = usr::kClientShmWindow;; extra = 0) {
        const uint32_t bytes = Iso9660Fs::kCacheBytes + extra;
        const int32_t id = usr::shm_create(ring, bytes);
        if (id > 0) {
            fs.shm_buf = reinterpret_cast<char*>(usr::shm_map(ring, id, bytes));
            if (fs.shm_buf) {
                fs.shm_id = id;
                fs.window_bytes = extra;
                break;
            }
            usr::shm_unmap(ring, id);
        }
        if (!extra) usr::exit(ring, 1);
    }

    // Serves nothing but the volume that mount names.
    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/iso";
    char dev_path[usr::kDevicePath]{};
    const int32_t dev = args.open(ring, &dev_path);
    if (dev < 0 || !fs.link.init(ring, dev_path, args.open_flags(), dev) || !fs.probe_and_mount(dev)) usr::exit(ring, 1);
    fs.blk_fd = dev;

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)), abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFsSpace | abi::kServeFileControl | abi::kServeReadOnly, 103);
    usr::set_serve_fstype(serve, "iso9660");
    const int32_t ep_root = usr::ring_call(ring, serve);

    abi::IpcMsg msg;
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             static_cast<uint32_t>(ep_root),
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 104));
        if (r <= 0) continue;

        int32_t reply_status = abi::kErrOk;
        usr::StatReply stat;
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
                g_fids.close(ch->fid);
                ch->fid = 0;
            }
            reply_status = ch->err;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            IsoEntry ent;
            if (usr::is_fs_space(pv)) {
                reply_status = usr::open_fs_space(msg.file_offset);
            } else if ((reply_status = usr::open_read_only(fs, usr::Client(ring, msg), pv, msg.file_offset, ent)) == abi::kErrOk) {
                const int32_t slot = g_fids.free_slot();
                if (slot < 0) {
                    reply_status = abi::kErrNoMem;
                } else {
                    g_fids[slot] = OpenFid{true, ent};
                    reply_status = slot + 1;
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (fid == usr::kFsSpaceFid) {
                char* dst = msg.shm_id ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                reply_status = usr::read_fs_space(msg, dst, {.blocks = fs.blocks, .block_size = fs.block_size}, args.dev);
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else {
                    const IsoEntry& e = g_fids[fid - 1].ent;
                    if (e.is_dir) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            return fs.list_dir(e, out) ? abi::kErrOk : abi::kErrIo;
                        });
                    } else {
                        reply_status = fs.read_file(e, msg.file_offset, dst + msg.shm_offset, msg.len);
                        if (reply_status >= 0 && static_cast<uint32_t>(reply_status) < msg.len) dst[msg.shm_offset + static_cast<uint32_t>(reply_status)] = '\0';
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            g_fids.close(fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            IsoEntry ent;
            if (g_fids.open(msg.fid)) {
                ent = g_fids[msg.fid - 1].ent;
            } else if (msg.fid != 0 || !pv.ok()) {
                reply_status = abi::kErrNoEnt;
            } else {
                usr::Walked<IsoEntry> w;
                reply_status = usr::walk(fs, usr::Client(ring, msg), pv.data(), pv.len(), !(msg.file_offset & abi::kStatNoFollow), w);
                ent = w.node;
            }
            if (reply_status == abi::kErrOk) {
                const uint32_t kind = ent.is_dir ? 2u : fs.is_link(ent) ? 3u : 1u;
                const uint32_t size = ent.is_dir ? 0u : ent.data_len;
                reply_status = stat.status(kind, size);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            reply_status = file_control(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir) ||
                   op == static_cast<uint32_t>(abi::OpCode::kUnlink) ||
                   op == static_cast<uint32_t>(abi::OpCode::kRename) || op == static_cast<uint32_t>(abi::OpCode::kLink)) {
            reply_status = usr::refuse_change<IsoEntry>(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            reply_status = abi::kErrPerm;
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

        abi::Sqe reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_status), 105);
        stat.put(reply);
        usr::reply_link(reply);
        usr::ring_call(ring, reply);
    }
}
