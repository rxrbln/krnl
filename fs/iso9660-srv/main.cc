// ISO 9660 CD-ROM filesystem server with Rock Ridge and Joliet support
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fs_space.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/ring_client.h"
#include "abi/endian.h"

namespace {

using abi::rd_le16;
using abi::rd_le32;

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off = 0, uint32_t len = 0) {
    static usr::ClientShmWindow w{};
    return w.map(ring, shm_id, off, len);
}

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
    uint32_t extent_lba;
    uint32_t data_len;
    uint32_t mode;
    bool     is_dir;
};

struct Iso9660Fs {
    abi::IoRing* ring;
    int32_t  blk_fd;
    uint32_t shm_id;
    char*    shm_buf;

    uint32_t blocks;
    uint32_t block_size; // 2048
    uint32_t sec_per_blk;
    IsoEntry root;
    bool     mounted;

    // 8-slot 2048-byte logical-block cache inside 16 KiB SHM.
    static constexpr size_t kCacheSlots = 8;
    uint32_t cache_lba[kCacheSlots];
    uint32_t cache_age[kCacheSlots];
    bool     cache_valid[kCacheSlots];
    uint32_t cache_clock;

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
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd),
                                    0, 2048u, 0, 300);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = shm_id;
        sq.offset = static_cast<uint32_t>(victim) * 2048u;
        sq.aux[1] = static_cast<uint64_t>(lba) << 11; // 2048 bytes per ISO block
        int32_t r = abi::kErrAgain;
        while (r == abi::kErrAgain) r = usr::ring_call(*ring, sq);
        if (r < 0) return nullptr;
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
            if (vd[1] != 'C' || vd[2] != 'D' || vd[3] != '0' || vd[4] != '0' || vd[5] != '1') return false;
            if (vd[0] == 255u) return false; // Volume Descriptor Set Terminator
            if (vd[0] == 1u && vd[6] == 1u) {
                const uint16_t lbs = rd_le16(vd + 128);
                if (lbs != 2048u) return false;
                block_size = lbs;
                blocks = rd_le32(vd + 80);
                sec_per_blk = lbs / 512u;
                const uint8_t* rrec = vd + 156;
                root.extent_lba = rd_le32(rrec + 2);
                root.data_len   = rd_le32(rrec + 10);
                root.is_dir     = true;
                root.mode       = 0x41EDu;
                mounted = true;
                return true;
            }
        }
        return false;
    }

    // Parse Rock Ridge NM/PX extensions from the System Use area of a directory record.
    void parse_rock_ridge(const uint8_t* rec, uint8_t rec_len, uint8_t fi_len,
                          char* nm_out, size_t* nm_len, uint32_t* mode_out) {
        *nm_len = 0;
        size_t su_off = 33u + fi_len + ((fi_len & 1u) ? 0u : 1u);
        while (su_off + 4u <= rec_len) {
            const uint8_t s0 = rec[su_off + 0];
            const uint8_t s1 = rec[su_off + 1];
            const uint8_t slen = rec[su_off + 2];
            if (slen < 4u || su_off + slen > rec_len) break;
            if (s0 == 'N' && s1 == 'M' && slen >= 5u) {
                const uint8_t flags = rec[su_off + 4];
                if ((flags & 0x06u) == 0) { // not CURRENT/PARENT
                    for (size_t k = 5; k < slen && *nm_len < 254u; ++k) {
                        nm_out[(*nm_len)++] = static_cast<char>(rec[su_off + k]);
                    }
                }
            } else if (s0 == 'P' && s1 == 'X' && slen >= 12u) {
                *mode_out = rd_le32(rec + su_off + 4);
            }
            su_off += slen;
        }
        nm_out[*nm_len] = '\0';
    }

    // Format standard ISO 9660 filename (strip ";1" and trailing ".").
    static void format_iso_name(const uint8_t* fi, uint8_t fi_len, char* out, size_t* out_len) {
        size_t n = 0;
        for (size_t i = 0; i < fi_len && n < 254u; ++i) {
            if (fi[i] == ';') break;
            out[n++] = static_cast<char>(fi[i]);
        }
        if (n > 0 && out[n - 1] == '.') --n;
        out[n] = '\0';
        *out_len = n;
    }

    bool dir_lookup(const IsoEntry& dir, const char* name, size_t nlen, IsoEntry* out) {
        uint32_t rem = dir.data_len;
        uint32_t lba = dir.extent_lba;
        while (rem > 0) {
            const uint8_t* blk = read_lba(lba);
            if (!blk) return false;
            const uint32_t lim = (rem < 2048u) ? rem : 2048u;
            uint32_t off = 0;
            while (off < lim) {
                const uint8_t rlen = blk[off];
                if (rlen == 0) break;
                if (rlen < 34u || off + rlen > lim) break;
                const uint8_t fi_len = blk[off + 32];
                const uint8_t flags  = blk[off + 25];
                const bool is_special = (fi_len == 1u && (blk[off + 33] == 0u || blk[off + 33] == 1u));
                if (!is_special && 33u + fi_len <= rlen) {
                    char rr_name[256]{};
                    size_t rr_len = 0;
                    uint32_t mode = ((flags & 2u) != 0) ? 0x41EDu : 0x8124u;
                    parse_rock_ridge(blk + off, rlen, fi_len, rr_name, &rr_len, &mode);
                    bool matched = false;
                    if (rr_len > 0) {
                        matched = name_eq(rr_name, rr_len, name, nlen, false);
                    } else {
                        char iso_name[256]{};
                        size_t iso_len = 0;
                        format_iso_name(blk + off + 33, fi_len, iso_name, &iso_len);
                        matched = name_eq(iso_name, iso_len, name, nlen, true);
                    }
                    if (matched) {
                        out->extent_lba = rd_le32(blk + off + 2);
                        out->data_len   = rd_le32(blk + off + 10);
                        out->is_dir     = (flags & 2u) != 0;
                        out->mode       = mode;
                        return true;
                    }
                }
                off += rlen;
            }
            if (rem <= 2048u) break;
            rem -= 2048u;
            ++lba;
        }
        return false;
    }

    bool resolve_path(const char* rel, size_t rlen, IsoEntry* out) {
        while (rlen > 0 && rel[0] == '/') { ++rel; --rlen; }
        while (rlen > 0 && rel[rlen - 1] == '/') --rlen;
        if (rlen == 0 || (rlen == 1 && rel[0] == '.')) {
            *out = root;
            return true;
        }
        IsoEntry cur = root;
        size_t p = 0;
        while (p < rlen) {
            while (p < rlen && rel[p] == '/') ++p;
            if (p >= rlen) break;
            size_t start = p;
            while (p < rlen && rel[p] != '/') ++p;
            if (!cur.is_dir) return false;
            IsoEntry next{};
            if (!dir_lookup(cur, rel + start, p - start, &next)) return false;
            cur = next;
        }
        *out = cur;
        return true;
    }

    size_t list_dir(const IsoEntry& dir, char* out, size_t cap) {
        size_t pos = 0;
        uint32_t rem = dir.data_len;
        uint32_t lba = dir.extent_lba;
        while (rem > 0) {
            const uint8_t* blk = read_lba(lba);
            if (!blk) return pos;
            const uint32_t lim = (rem < 2048u) ? rem : 2048u;
            uint32_t off = 0;
            while (off < lim) {
                const uint8_t rlen = blk[off];
                if (rlen == 0 || rlen < 34u || off + rlen > lim) break;
                const uint8_t fi_len = blk[off + 32];
                const uint8_t flags  = blk[off + 25];
                const bool is_special = (fi_len == 1u && (blk[off + 33] == 0u || blk[off + 33] == 1u));
                if (!is_special && 33u + fi_len <= rlen) {
                    char rr_name[256]{};
                    size_t rr_len = 0;
                    uint32_t mode = 0;
                    parse_rock_ridge(blk + off, rlen, fi_len, rr_name, &rr_len, &mode);
                    char iso_name[256]{};
                    size_t iso_len = 0;
                    const char* disp = rr_name;
                    size_t dlen = rr_len;
                    if (rr_len == 0) {
                        format_iso_name(blk + off + 33, fi_len, iso_name, &iso_len);
                        disp = iso_name;
                        dlen = iso_len;
                    }
                    if (pos > 0 && pos + 1 < cap) out[pos++] = ' ';
                    for (size_t k = 0; k < dlen && pos + 2 < cap; ++k) out[pos++] = disp[k];
                    if ((flags & 2u) != 0 && pos + 1 < cap) out[pos++] = '/';
                }
                off += rlen;
            }
            if (rem <= 2048u) break;
            rem -= 2048u;
            ++lba;
        }
        return pos;
    }
};

struct OpenFid {
    bool used;
    IsoEntry ent;
};

usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, 16384, 0, 100));
    char* shm_buf = shm_id > 0 ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), 16384)) : nullptr;

    static Iso9660Fs fs{};
    fs.ring = &ring;
    fs.shm_id = static_cast<uint32_t>(shm_id);
    fs.shm_buf = shm_buf;

    // Serves nothing but the volume that mount names.
    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/iso";
    const int32_t dev = args.open(ring);
    if (dev < 0 || !fs.probe_and_mount(dev)) usr::exit(ring, 1);
    fs.blk_fd = dev;

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)), abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFsSpace | abi::kServeReadOnly, 103);
    serve.aux[0] = static_cast<uint32_t>(abi::FsType::kIso9660);
    const int32_t ep_root = usr::ring_call(ring, serve);

    abi::IpcMsg msg;
    for (;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             static_cast<uint32_t>(ep_root),
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 104));
        if (r <= 0) continue;

        int32_t reply_status = abi::kErrOk;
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
            if ((msg.file_offset & abi::kOpenWrite) != 0) {
                reply_status = abi::kErrPerm;
            } else {
                usr::IpcPathView pv(ring, msg);
                IsoEntry ent{};
                if (usr::is_fs_space(pv)) {
                    reply_status = usr::open_fs_space(msg.file_offset);
                } else if (!pv.ok() || !fs.resolve_path(pv.data(), pv.len(), &ent)) {
                    reply_status = abi::kErrNoEnt;
                } else if (abi::must_create(msg.file_offset)) {
                    reply_status = abi::kErrExists;
                } else {
                    const int32_t slot = g_fids.free_slot();
                    if (slot < 0) {
                        reply_status = abi::kErrNoMem;
                    } else {
                        g_fids[slot].used = true;
                        g_fids[slot].ent = ent;
                        reply_status = slot + 1;
                    }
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
                        char lbuf[512]{};
                        const size_t lpos = fs.list_dir(e, lbuf, sizeof(lbuf));
                        size_t start = 0;
                        const size_t n = usr::read_window(lpos, msg.file_offset, msg.len, &start);
                        if (dst) {
                            for (size_t i = 0; i < n; ++i) dst[msg.shm_offset + i] = lbuf[start + i];
                            if (n < msg.len) dst[msg.shm_offset + n] = '\0';
                        }
                        reply_status = static_cast<int32_t>(n);
                    } else {
                        const uint32_t foff = msg.file_offset;
                        size_t to_read = (foff < e.data_len) ? (e.data_len - foff) : 0u;
                        if (to_read > msg.len) to_read = msg.len;
                        size_t copied = 0;
                        while (copied < to_read) {
                            const uint32_t cur = foff + static_cast<uint32_t>(copied);
                            const uint32_t lba = e.extent_lba + (cur / 2048u);
                            const uint32_t boff = cur % 2048u;
                            size_t chunk = 2048u - boff;
                            if (chunk > to_read - copied) chunk = to_read - copied;
                            const uint8_t* bp = fs.read_lba(lba);
                            if (!bp) break;
                            if (dst) {
                                for (size_t i = 0; i < chunk; ++i) {
                                    dst[msg.shm_offset + copied + i] = static_cast<char>(bp[boff + i]);
                                }
                            }
                            copied += chunk;
                        }
                        if (dst && copied < msg.len) dst[msg.shm_offset + copied] = '\0';
                        reply_status = static_cast<int32_t>(copied);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            g_fids.close(fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            IsoEntry ent{};
            const bool by_fid = g_fids.open(msg.fid);
            if (by_fid) ent = g_fids[msg.fid - 1].ent;
            if (!by_fid && (msg.fid != 0 || !pv.ok() || !fs.resolve_path(pv.data(), pv.len(), &ent))) {
                reply_status = abi::kErrNoEnt;
            } else {
                const uint32_t kind = ent.is_dir ? 2u : 1u;
                const uint32_t size = ent.is_dir ? 0u : ent.data_len;
                abi::StatInfo st{};
                st.inode = ent.extent_lba;
                st.kind = kind;
                st.size = size;
                st.blocks = (size + 511u) / 512u;
                if (msg.shm_id != 0 && (msg.reserved & abi::kIpcFlagPathShm) == 0) {
                    char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, sizeof(st));
                    if (dst) {
                        const auto* s = reinterpret_cast<const uint8_t*>(&st);
                        for (size_t i = 0; i < sizeof(st); ++i) dst[msg.shm_offset + i] = static_cast<char>(s[i]);
                    }
                }
                reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite) ||
                   op == static_cast<uint32_t>(abi::OpCode::kMkdir) ||
                   op == static_cast<uint32_t>(abi::OpCode::kUnlink) ||
                   op == static_cast<uint32_t>(abi::OpCode::kRename)) {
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

        usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id,
                                           0, 0, static_cast<uint32_t>(reply_status), 105));
    }
}
