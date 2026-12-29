// Audio CD (CD-DA) virtual filesystem server: exposes audio tracks as 44.1 kHz AIFF files
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/fs_space.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/ring_client.h"

namespace {

constexpr uint32_t kCddaFrameBytes  = 2352u;
constexpr uint32_t kSamplesPerFrame = 588u;
constexpr size_t   kAiffHeaderBytes = 54u;
constexpr size_t   kMaxTracks       = 99u;

using usr::map_client_shm;

void build_aiff_header(uint8_t hdr[kAiffHeaderBytes], uint32_t num_sample_frames) {
    const uint32_t pcm_bytes = num_sample_frames * 4u;
    const uint32_t form_size = 4u + 26u + 16u + pcm_bytes;
    for (size_t i = 0; i < kAiffHeaderBytes; ++i) hdr[i] = 0;

    hdr[0] = 'F'; hdr[1] = 'O'; hdr[2] = 'R'; hdr[3] = 'M';
    abi::wr_be32(hdr + 4, form_size);
    hdr[8] = 'A'; hdr[9] = 'I'; hdr[10] = 'F'; hdr[11] = 'F';

    hdr[12] = 'C'; hdr[13] = 'O'; hdr[14] = 'M'; hdr[15] = 'M';
    abi::wr_be32(hdr + 16, 18u);
    abi::wr_be16(hdr + 20, 2u);
    abi::wr_be32(hdr + 22, num_sample_frames);
    abi::wr_be16(hdr + 26, 16u);
    static constexpr uint8_t kRate44100[10] = {0x40, 0x0E, 0xAC, 0x44, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    for (size_t i = 0; i < 10; ++i) hdr[28 + i] = kRate44100[i];

    hdr[38] = 'S'; hdr[39] = 'S'; hdr[40] = 'N'; hdr[41] = 'D';
    abi::wr_be32(hdr + 42, 8u + pcm_bytes);
}

struct TrackEntry {
    uint32_t number = 0;
    uint32_t start_lba = 0;
    uint32_t length = 0; // CD-DA sectors
    uint32_t file_size = 0; // 54 + length * 2352
    bool     is_audio = false;
    char     name[16]{}; // "track01.aiff"
};

int32_t parse_disk_num(const char* dev) {
    if (!dev) return -1;
    for (size_t i = 0; dev[i] != '\0'; ++i) {
        if (dev[i] == 'b' && dev[i + 1] == 'l' && dev[i + 2] == 'k' &&
            dev[i + 3] >= '0' && dev[i + 3] <= '9') {
            int32_t v = 0;
            for (size_t j = i + 3; dev[j] >= '0' && dev[j] <= '9'; ++j) {
                v = v * 10 + (dev[j] - '0');
            }
            return v;
        }
    }
    return -1;
}

uint32_t parse_dec(const char*& p, const char* end) {
    uint32_t v = 0;
    while (p < end && *p >= '0' && *p <= '9') {
        v = v * 10u + static_cast<uint32_t>(*p - '0');
        ++p;
    }
    return v;
}

bool str_eq_n(const char* a, size_t alen, const char* b) {
    size_t i = 0;
    for (; i < alen && b[i] != '\0'; ++i) {
        if (a[i] != b[i]) return false;
    }
    return i == alen && b[i] == '\0';
}

struct CddaFs {
    abi::IoRing* ring = nullptr;
    int32_t  cdda_fd = -1;
    uint32_t shm_id = 0;
    char*    shm_buf = nullptr;
    uint32_t total_sectors = 0;
    uint32_t track_count = 0;
    TrackEntry tracks[kMaxTracks]{};
    bool     accurate_stream = false;

    static constexpr uint32_t kRaSectors = 16u;
    static constexpr size_t   kTailBytes = 64u;
    uint32_t buf_lba = 0;
    uint32_t buf_count = 0;
    bool     tail_valid = false;
    uint32_t tail_lba = 0;
    uint8_t  tail_raw[kTailBytes]{};

    // Reads a multi-sector read-ahead chunk (up to 16 sectors) and byte-swaps LE16 -> BE16 in place.
    // On old drives without MMC Accurate Stream, overlaps 1 sector and aligns to the previous tail.
    const uint8_t* read_cdda_be16(uint32_t lba, uint32_t track_end_lba) {
        if (buf_count > 0u && lba >= buf_lba && lba < buf_lba + buf_count) {
            return reinterpret_cast<const uint8_t*>(shm_buf) + static_cast<size_t>(lba - buf_lba) * kCddaFrameBytes;
        }
        uint32_t count = (track_end_lba > lba) ? (track_end_lba - lba) : 1u;
        if (count > kRaSectors) count = kRaSectors;

        const bool overlap = !accurate_stream && tail_valid && lba > 0u && lba == tail_lba + 1u;
        const uint32_t req_lba = overlap ? (lba - 1u) : lba;
        const uint32_t req_secs = overlap ? (count + 1u) : count;
        const uint32_t req_bytes = req_secs * kCddaFrameBytes;

        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(cdda_fd),
                                    0, req_bytes, 0, 310);
        sq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        sq.aux[0] = shm_id;
        sq.offset = 0;
        sq.aux[1] = static_cast<uint64_t>(req_lba) * kCddaFrameBytes;
        const int32_t r = usr::call_service(*ring, sq);
        if (r != static_cast<int32_t>(req_bytes)) {
            buf_count = 0;
            tail_valid = false;
            return nullptr;
        }

        auto* raw = reinterpret_cast<uint8_t*>(shm_buf);
        const size_t data_bytes = static_cast<size_t>(count) * kCddaFrameBytes;
        if (overlap) {
            // Find the 64-byte fingerprint of the previous chunk's tail inside the overlapped sector.
            const size_t expected = kCddaFrameBytes - kTailBytes;
            int32_t delta = 0;
            bool matched = (__builtin_memcmp(raw + expected, tail_raw, kTailBytes) == 0);
            if (!matched) {
                const int32_t max_off = static_cast<int32_t>(kCddaFrameBytes / 2u);
                for (int32_t d = 4; d <= max_off && !matched; d += 4) {
                    if (expected >= static_cast<size_t>(d) &&
                        __builtin_memcmp(raw + expected - static_cast<size_t>(d), tail_raw, kTailBytes) == 0) {
                        delta = -d;
                        matched = true;
                    } else if (expected + static_cast<size_t>(d) + kTailBytes <= req_bytes &&
                               __builtin_memcmp(raw + expected + static_cast<size_t>(d), tail_raw, kTailBytes) == 0) {
                        delta = d;
                        matched = true;
                    }
                }
            }
            size_t start = static_cast<size_t>(static_cast<int32_t>(kCddaFrameBytes) + delta);
            if (start + data_bytes > req_bytes) start = req_bytes - data_bytes;
            for (size_t i = 0; i < data_bytes; ++i) raw[i] = raw[start + i];
        }

        if (!accurate_stream) {
            __builtin_memcpy(tail_raw, raw + data_bytes - kTailBytes, kTailBytes);
            tail_lba = lba + count - 1u;
            tail_valid = true;
        }

        for (size_t i = 0; i < data_bytes; i += 2u) {
            const uint8_t tmp = raw[i];
            raw[i] = raw[i + 1u];
            raw[i + 1u] = tmp;
        }
        buf_lba = lba;
        buf_count = count;
        return raw;
    }

    bool probe_and_mount(const char* dev_path, bool explicit_type) {
        const int32_t disk_num = parse_disk_num(dev_path);
        if (disk_num < 0) return false;

        // Open raw CD-DA endpoint (/dev/blkN.cdda) — fails immediately on non-optical drives.
        char cdda_path[32];
        (void)usr::fmt_buf(cdda_path, "/dev/blk%u.cdda", static_cast<unsigned>(disk_num));
        cdda_fd = usr::p9_open(*ring, cdda_path, abi::kOpenRead);
        if (cdda_fd < 0) return false;

        // Query TOC via /dev/blk0.ctl.
        const int32_t ctl_fd = usr::p9_open(*ring, "/dev/blk0.ctl", abi::kOpenRead | abi::kOpenWrite);
        if (ctl_fd < 0) return false;

        char cmd[48];
        const size_t cp = usr::fmt_buf(cmd, "optical %u toc", static_cast<unsigned>(disk_num));
        abi::Sqe wq = usr::make_sqe(
            abi::OpCode::kWrite, static_cast<uint32_t>(ctl_fd),
            reinterpret_cast<uintptr_t>(cmd), static_cast<uint32_t>(cp), 0, 311);
        wq.flags = abi::kSqeFlagWaitReply;
        const int32_t wr = usr::call_service(*ring, wq);
        if (wr < 0) { usr::close(*ring, ctl_fd); return false; }

        abi::Sqe rq = usr::make_sqe(
            abi::OpCode::kRead, static_cast<uint32_t>(ctl_fd),
            0, 1024u, 0, 312);
        rq.flags = abi::kSqeFlagShm | abi::kSqeFlagWaitReply;
        rq.aux[0] = shm_id;
        rq.offset = 0;
        rq.aux[1] = 0;
        const int32_t rd = usr::call_service(*ring, rq);
        usr::close(*ring, ctl_fd);
        if (rd <= 0) return false;
        char buf[1025]{};
        const size_t n = (static_cast<size_t>(rd) < sizeof(buf) - 1u) ? static_cast<size_t>(rd) : (sizeof(buf) - 1u);
        __builtin_memcpy(buf, shm_buf, n);
        buf[n] = '\0';

        // Find "optical=[...]"
        const char* tag = nullptr;
        for (size_t i = 0; i + 9u < n; ++i) {
            if (__builtin_memcmp(buf + i, "optical=[", 9) == 0) { tag = buf + i + 9; break; }
        }
        if (!tag) return false;
        const char* end = tag;
        while (*end && *end != ']') ++end;

        uint32_t audio_tracks = 0;
        const char* q = tag;
        while (q < end && track_count < kMaxTracks) {
            while (q < end && *q == ' ') ++q;
            if (q + 10 <= end && __builtin_memcmp(q, "accurate=1", 10) == 0) {
                accurate_stream = true;
            } else if (q + 2 < end && q[0] == 't' && q[1] >= '0' && q[1] <= '9') {
                ++q;
                const uint32_t num = parse_dec(q, end);
                if (q >= end || *q != '=') { while (q < end && *q != ' ') ++q; continue; }
                ++q;
                const uint32_t start = parse_dec(q, end);
                if (q >= end || *q != ':') { while (q < end && *q != ' ') ++q; continue; }
                ++q;
                const uint32_t len = parse_dec(q, end);
                if (q >= end || *q != ':') { while (q < end && *q != ' ') ++q; continue; }
                ++q;
                const bool is_audio = (q + 5 <= end && __builtin_memcmp(q, "audio", 5) == 0);
                if (is_audio) ++audio_tracks;
                if ((is_audio || explicit_type) && len > 0u) {
                    TrackEntry& t = tracks[track_count++];
                    t.number = num;
                    t.start_lba = start;
                    t.length = len;
                    t.file_size = static_cast<uint32_t>(kAiffHeaderBytes) + len * kCddaFrameBytes;
                    t.is_audio = is_audio;
                    t.name[0] = 't'; t.name[1] = 'r'; t.name[2] = 'a'; t.name[3] = 'c'; t.name[4] = 'k';
                    t.name[5] = static_cast<char>('0' + ((num / 10u) % 10u));
                    t.name[6] = static_cast<char>('0' + (num % 10u));
                    t.name[7] = '.'; t.name[8] = 'a'; t.name[9] = 'i'; t.name[10] = 'f'; t.name[11] = 'f';
                    t.name[12] = '\0';
                    total_sectors += len;
                }
            }
            while (q < end && *q != ' ') ++q;
        }
        // Auto-probe requires at least one genuine audio track; explicit `-t cdda` allows any TOC track.
        if (track_count == 0u || (!explicit_type && audio_tracks == 0u)) return false;
        return true;
    }

    int32_t find_track(const char* path, size_t len) const {
        while (len > 0 && path[0] == '/') { ++path; --len; }
        while (len > 0 && path[len - 1] == '/') --len;
        if (len == 0 || (len == 1 && path[0] == '.')) return -2; // root directory
        for (uint32_t i = 0; i < track_count; ++i) {
            if (str_eq_n(path, len, tracks[i].name)) return static_cast<int32_t>(i);
        }
        return -1;
    }

    void list_root(usr::DirText& out) const {
        for (uint32_t i = 0; i < track_count; ++i) out.add(tracks[i].name, usr::cstr_len(tracks[i].name), false);
    }
};

struct FidSlot {
    bool    used = false;
    bool    is_dir = false;
    int32_t track_idx = -1;
};

usr::OpenFiles<FidSlot> g_fids;
usr::ClientChains g_chains;

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);

    usr::MountArgs args(ring);
    if (!args.dev || !args.at) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    // Check if explicit "-t cdda" / "force" was passed in mount options (via rw/force flag).
    bool explicit_type = false;
    if (args.rw) explicit_type = true;

    CddaFs fs{};
    fs.ring = &ring;
    constexpr uint32_t kShmBytes = 49152u; // 48 KiB: holds up to 17 x 2352 B CD-DA sectors (16 RA + 1 overlap)
    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kShmBytes, 0, 305));
    uint64_t shm_va = 0;
    if (shm_id > 0) {
        abi::Sqe mq = usr::make_sqe(abi::OpCode::kShmMap, static_cast<uint32_t>(shm_id), 0, kShmBytes,
                                    abi::kProtRead | abi::kProtWrite, 306);
        mq.aux[0] = reinterpret_cast<uintptr_t>(&shm_va);
        if (usr::ring_call(ring, mq) == 0 && shm_va != 0) {
            fs.shm_id = static_cast<uint32_t>(shm_id);
            fs.shm_buf = reinterpret_cast<char*>(static_cast<uintptr_t>(shm_va));
        }
    }

    if (!fs.shm_buf || !fs.probe_and_mount(args.dev, explicit_type)) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    const int32_t ep = usr::ring_call(ring, usr::make_sqe(
        abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(args.at),
        static_cast<uint32_t>(usr::cstr_len(args.at)),
        abi::kServePrefix | abi::kServeBatch | abi::kServeFiles | abi::kServeFsSpace | abi::kServeReadOnly, 307));
    if (ep < 0) {
        usr::queue_exit(ring, 1);
        abi::sys_ring_enter(&ring, 0);
        for (;;) {}
    }

    abi::IpcMsg msg{};
    for (;;) {
        const int32_t r = usr::ipc_recv(ring, usr::make_sqe(
            abi::OpCode::kIpcRecv, static_cast<uint32_t>(ep),
            reinterpret_cast<uintptr_t>(&msg), sizeof(msg), 0, 308));
        if (r <= 0) continue;

        const uint32_t op = msg.op;
        int32_t reply_status = abi::kErrOk;
        const bool is_linked = (msg.reserved & abi::kIpcFlagLink) != 0;
        const bool use_last_fid = (msg.reserved & abi::kIpcFlagLastFid) != 0;
        usr::ClientChain* ch = (is_linked || use_last_fid) ? g_chains.get(msg.client_id) : nullptr;
        if (use_last_fid) msg.fid = ch ? ch->fid : 0u;

        if (ch && ch->err < 0) {
            if (op == static_cast<uint32_t>(abi::OpCode::kClose) && use_last_fid && g_fids.open(ch->fid)) {
                g_fids.close(ch->fid);
                ch->fid = 0;
            }
            reply_status = ch->err;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            if ((msg.file_offset & abi::kOpenWrite) != 0) {
                reply_status = abi::kErrPerm;
            } else {
                usr::IpcPathView pv(ring, msg);
                if (usr::is_fs_space(pv)) {
                    reply_status = usr::open_fs_space(msg.file_offset);
                } else if (!pv.ok()) {
                    reply_status = abi::kErrInval;
                } else {
                    const int32_t idx = fs.find_track(pv.data(), pv.len());
                    if (idx == -1) {
                        reply_status = abi::kErrNoEnt;
                    } else if (abi::must_create(msg.file_offset)) {
                        reply_status = abi::kErrExists;
                    } else {
                        const int32_t slot = g_fids.free_slot();
                        if (slot < 0) {
                            reply_status = abi::kErrNoMem;
                        } else {
                            g_fids[slot].used = true;
                            g_fids[slot].is_dir = (idx == -2);
                            g_fids[slot].track_idx = idx;
                            reply_status = slot + 1;
                        }
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (fid == usr::kFsSpaceFid) {
                char* dst = msg.shm_id ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                reply_status = usr::read_fs_space(msg, dst, {.blocks = fs.total_sectors, .block_size = kCddaFrameBytes}, args.dev);
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else {
                    const FidSlot& f = g_fids[fid - 1];
                    if (f.is_dir) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            fs.list_root(out);
                            return abi::kErrOk;
                        });
                    } else {
                        const TrackEntry& t = fs.tracks[f.track_idx];
                        const uint32_t foff = (msg.file_offset < t.file_size) ? static_cast<uint32_t>(msg.file_offset) : t.file_size;
                        size_t to_read = (msg.file_offset < t.file_size) ? (t.file_size - foff) : 0u;
                        if (to_read > msg.len) to_read = msg.len;

                        uint8_t hdr[kAiffHeaderBytes];
                        if (foff < kAiffHeaderBytes) build_aiff_header(hdr, t.length * kSamplesPerFrame);

                        size_t copied = 0;
                        while (copied < to_read) {
                            const uint32_t cur = foff + static_cast<uint32_t>(copied);
                            if (cur < kAiffHeaderBytes) {
                                size_t chunk = kAiffHeaderBytes - cur;
                                if (chunk > to_read - copied) chunk = to_read - copied;
                                for (size_t i = 0; i < chunk; ++i) {
                                    dst[msg.shm_offset + copied + i] = static_cast<char>(hdr[cur + i]);
                                }
                                copied += chunk;
                            } else {
                                const uint32_t pcm_off = cur - static_cast<uint32_t>(kAiffHeaderBytes);
                                const uint32_t lba = t.start_lba + (pcm_off / kCddaFrameBytes);
                                const uint32_t boff = pcm_off % kCddaFrameBytes;
                                size_t chunk = kCddaFrameBytes - boff;
                                if (chunk > to_read - copied) chunk = to_read - copied;
                                const uint8_t* bp = fs.read_cdda_be16(lba, t.start_lba + t.length);
                                if (!bp) break;
                                for (size_t i = 0; i < chunk; ++i) {
                                    dst[msg.shm_offset + copied + i] = static_cast<char>(bp[boff + i]);
                                }
                                copied += chunk;
                            }
                        }
                        if (copied < msg.len) dst[msg.shm_offset + copied] = '\0';
                        reply_status = copied || !to_read ? static_cast<int32_t>(copied) : static_cast<int32_t>(abi::kErrIo);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            g_fids.close(msg.fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            bool is_dir = false;
            int32_t idx = -1;
            if (g_fids.open(msg.fid)) {
                is_dir = g_fids[msg.fid - 1].is_dir;
                idx = g_fids[msg.fid - 1].track_idx;
            } else if (msg.fid == 0 && pv.ok()) {
                idx = fs.find_track(pv.data(), pv.len());
                is_dir = (idx == -2);
            }
            if (!is_dir && idx < 0) {
                reply_status = abi::kErrNoEnt;
            } else {
                const uint32_t kind = is_dir ? 2u : 1u;
                const uint32_t size = is_dir ? 0u : fs.tracks[idx].file_size;
                abi::StatInfo st{};
                st.inode = is_dir ? 1u : (fs.tracks[idx].number + 1u);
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
                   op == static_cast<uint32_t>(abi::OpCode::kRename) || op == static_cast<uint32_t>(abi::OpCode::kLink)) {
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
                                           0, 0, static_cast<uint32_t>(reply_status), 309));
    }
}
