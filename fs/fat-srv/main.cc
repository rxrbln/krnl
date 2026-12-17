// FAT filesystem server with VFAT long names and exFAT
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fs_space.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/ring_client.h"
#include "abi/endian.h"
#include "exfat_write.h"

namespace {

using abi::rd_le16;
using abi::rd_le32;
using abi::wr_le16;
using abi::wr_le32;

char* map_client_shm(abi::IoRing& ring, uint32_t shm_id, uint32_t off = 0, uint32_t len = 0) {
    static usr::ClientShmWindow w{};
    return w.map(ring, shm_id, off, len);
}

constexpr uint32_t kFatEoc  = 0x0FFFFFF8u;
constexpr uint32_t kFatMask = 0x0FFFFFFFu;
constexpr uint8_t  kAttrReadOnly = 0x01u;
constexpr uint8_t  kAttrVolumeId = 0x08u;
constexpr uint8_t  kAttrLfn      = 0x0Fu;
constexpr uint8_t  kAttrDir      = 0x10u;
constexpr uint8_t  kAttrArchive  = 0x20u;

char to_upper(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - 'a' + 'A') : c;
}

bool name_eq_ci(const char* a, size_t alen, const char* b, size_t blen) {
    if (alen != blen) return false;
    for (size_t i = 0; i < alen; ++i) {
        if (to_upper(a[i]) != to_upper(b[i])) return false;
    }
    return true;
}

bool is_dot_or_dotdot(const char* s, size_t n) {
    return (n == 1 && s[0] == '.') || (n == 2 && s[0] == '.' && s[1] == '.');
}

uint8_t lfn_checksum(const uint8_t sname[11]) {
    uint8_t sum = 0;
    for (int i = 0; i < 11; ++i) {
        sum = static_cast<uint8_t>(((sum & 1u) ? 0x80u : 0u) + (sum >> 1) + sname[i]);
    }
    return sum;
}

void format_short_name(const uint8_t raw[11], char* out, size_t* out_len) {
    size_t n = 0;
    size_t base_end = 8;
    while (base_end > 0 && raw[base_end - 1] == ' ') --base_end;
    for (size_t i = 0; i < base_end; ++i) out[n++] = static_cast<char>(raw[i]);
    size_t ext_end = 3;
    while (ext_end > 0 && raw[8 + ext_end - 1] == ' ') --ext_end;
    if (ext_end > 0) {
        out[n++] = '.';
        for (size_t i = 0; i < ext_end; ++i) out[n++] = static_cast<char>(raw[8 + i]);
    }
    out[n] = '\0';
    *out_len = n;
}

bool is_valid_83_char(char c) {
    if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) return true;
    return c == '_' || c == '-' || c == '$' || c == '~' || c == '!' || c == '#';
}

// Build an 8.3 name; returns true if the input fits 8.3 losslessly without needing LFN.
bool make_short_name(const char* name, size_t len, uint32_t uniq_num, uint8_t out[11]) {
    for (int i = 0; i < 11; ++i) out[i] = ' ';
    size_t dot = len;
    for (size_t i = len; i > 0; --i) {
        if (name[i - 1] == '.') { dot = i - 1; break; }
    }
    bool exact = true;
    size_t bi = 0;
    for (size_t i = 0; i < dot; ++i) {
        char c = to_upper(name[i]);
        if (c != name[i] || !is_valid_83_char(c)) exact = false;
        if (c == ' ' || c == '.') { exact = false; continue; }
        if (!is_valid_83_char(c)) c = '_';
        if (bi < 8) out[bi++] = static_cast<uint8_t>(c);
        else exact = false;
    }
    if (bi == 0) { out[0] = '_'; bi = 1; exact = false; }
    size_t ei = 0;
    if (dot < len) {
        for (size_t i = dot + 1; i < len; ++i) {
            char c = to_upper(name[i]);
            if (c != name[i] || !is_valid_83_char(c)) exact = false;
            if (c == ' ' || c == '.') { exact = false; continue; }
            if (!is_valid_83_char(c)) c = '_';
            if (ei < 3) out[8 + ei++] = static_cast<uint8_t>(c);
            else exact = false;
        }
    }
    if (!exact || uniq_num > 0) {
        uint32_t u = (uniq_num > 0) ? uniq_num : 1u;
        char num[8];
        size_t nd = 0;
        uint32_t t = u;
        do { num[nd++] = static_cast<char>('0' + (t % 10u)); t /= 10u; } while (t > 0 && nd < 6);
        size_t keep = (bi + 1 + nd <= 8) ? bi : (8 - 1 - nd);
        out[keep] = '~';
        for (size_t k = 0; k < nd; ++k) out[keep + 1 + k] = static_cast<uint8_t>(num[nd - 1 - k]);
        for (size_t k = keep + 1 + nd; k < 8; ++k) out[k] = ' ';
        return false;
    }
    return exact;
}

struct DirEntryLoc : exfat::File {
    uint32_t dir_clus;
    uint32_t lfn_start_idx; // entry index within dir cluster chain
    uint32_t short_idx;
    uint32_t tail_clus = 0; // cluster containing the last byte, once known
};

struct Fat32Fs {
    exfat::WritableVolume ex;
    abi::IoRing* ring;
    int32_t  blk_fd;
    uint32_t shm_id;
    char*    shm_buf;

    uint32_t bytes_per_sec;
    uint32_t sec_per_clus;
    uint32_t clus_size;
    uint32_t rsvd_sec_cnt;
    uint32_t num_fats;
    uint32_t fat_sz32;
    uint32_t root_clus;
    uint32_t total_sec;
    uint32_t data_start_sec;
    uint32_t max_clus;
    uint32_t alloc_hint;
    bool     mounted;
    bool     trim_disabled;
    bool space_known;
    uint32_t free_clusters;

    // 32-slot write-back 512-byte sector cache inside 16 KiB SHM.
    static constexpr size_t kCacheSlots = 32;
    uint32_t cache_sec[kCacheSlots];
    uint32_t cache_age[kCacheSlots];
    bool     cache_valid[kCacheSlots];
    bool     cache_dirty[kCacheSlots];
    uint32_t cache_clock;
    bool write_lost; // a sector could not be written when its slot was needed; the next fsync says so

    // Whole sectors of file data can bypass both sector caches. The extra
    // SHM window never aliases the metadata slots above.
    static constexpr uint32_t kBulk = 65536;
    static constexpr uint32_t kShmSize = kCacheSlots * 512 + kBulk;

    bool transfer(bool write, uint32_t sec, char* dst, const char* src, uint32_t len) {
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (!cache_valid[i] || cache_sec[i] - sec >= len / 512) continue;
            if (cache_dirty[i] && !sec_io_slot(true, cache_sec[i], i)) return false;
            cache_valid[i] = cache_dirty[i] = false;
        }
        char* buf = shm_buf + kCacheSlots * 512;
        while (len) {
            const uint32_t n = len < kBulk ? len : kBulk;
            if (write) {
                if (src) __builtin_memcpy(buf, src, n);
                else __builtin_memset(buf, 0, n);
            }
            if (!sec_io_slot(write, sec, kCacheSlots, n)) return false;
            if (dst) {
                __builtin_memcpy(dst, buf, n);
                dst += n;
            }
            if (src) src += n;
            sec += n / 512;
            len -= n;
        }
        return true;
    }

    bool sec_io_slot(bool is_write, uint32_t sec, size_t slot, uint32_t len = 512) {
        abi::Sqe sq = usr::make_sqe(is_write ? abi::OpCode::kWrite : abi::OpCode::kRead,
                                    static_cast<uint32_t>(blk_fd), 0, len, 0, is_write ? 301 : 300);
        sq.flags = abi::kSqeFlagShm | (is_write ? abi::kSqeFlagWaitReply : 0u);
        sq.aux[0] = shm_id;
        sq.offset = static_cast<uint32_t>(slot) * 512u;
        sq.aux[1] = static_cast<uint64_t>(sec) << 9;
        int32_t r = abi::kErrAgain;
        while (r == abi::kErrAgain) r = usr::ring_call(*ring, sq);
        if (r != static_cast<int32_t>(len)) return false;
        // The block server keeps the sector in its write-back cache; fsync_all() flushes
        // the whole cache and the drive once. Flushing here made every evicted 512-byte
        // sector rewrite its whole 4 KiB page.
        return true;
    }

    size_t cache_pick(uint32_t sec, bool* hit) {
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (cache_valid[i] && cache_sec[i] == sec) {
                cache_age[i] = ++cache_clock;
                *hit = true;
                return i;
            }
        }
        size_t victim = 0;
        uint32_t oldest = 0xFFFFFFFFu;
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (!cache_valid[i]) { victim = i; break; }
            if (cache_age[i] < oldest) { oldest = cache_age[i]; victim = i; }
        }
        if (cache_valid[victim] && cache_dirty[victim]) {
            if (!sec_io_slot(true, cache_sec[victim], victim)) {
                write_lost = true;
                if (ex.fat) ex.failed = true;
            }
            cache_dirty[victim] = false;
        }
        cache_valid[victim] = false; // until the caller has filled it
        *hit = false;
        return victim;
    }

    uint8_t* sec_get(uint32_t sec, size_t* slot_out = nullptr) {
        bool hit = false;
        const size_t s = cache_pick(sec, &hit);
        if (!hit) {
            if (!sec_io_slot(false, sec, s)) return nullptr;
            cache_valid[s] = true;
            cache_dirty[s] = false;
            cache_sec[s] = sec;
            cache_age[s] = ++cache_clock;
        }
        if (slot_out) *slot_out = s;
        return reinterpret_cast<uint8_t*>(shm_buf) + s * 512u;
    }

    bool sec_read(uint32_t sec, uint8_t out[512]) {
        const uint8_t* p = sec_get(sec);
        if (!p) return false;
        for (size_t i = 0; i < 512; ++i) out[i] = p[i];
        return true;
    }

    bool sec_write(uint32_t sec, const uint8_t in[512]) {
        bool hit = false;
        const size_t s = cache_pick(sec, &hit);
        uint8_t* dst = reinterpret_cast<uint8_t*>(shm_buf) + s * 512u;
        if (in != dst) {
            for (size_t i = 0; i < 512; ++i) dst[i] = in[i];
        }
        cache_valid[s] = true;
        cache_dirty[s] = true;
        cache_sec[s] = sec;
        cache_age[s] = ++cache_clock;
        return true;
    }

    bool fsync_all() {
        bool ok = !write_lost;
        write_lost = false;
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (!cache_valid[i] || !cache_dirty[i]) continue;
            if (sec_io_slot(true, cache_sec[i], i)) cache_dirty[i] = false;
            else ok = false;
        }
        abi::Sqe sync = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, 0, 0, 302);
        sync.flags = abi::kSqeFlagShm;
        sync.aux[0] = shm_id;
        sync.aux[1] = abi::kBlkSyncDrive;
        return usr::call_service(*ring, sync) >= 0 && ok;
    }

    bool probe_and_mount(int32_t fd) {
        blk_fd = fd;
        for (size_t i = 0; i < kCacheSlots; ++i) { cache_valid[i] = false; cache_dirty[i] = false; }
        uint8_t bpb[512]{};
        if (!sec_read(0, bpb)) return false;
        if (bpb[510] != 0x55u || bpb[511] != 0xAAu) return false;
        if (!__builtin_memcmp(bpb + 3, "EXFAT   ", 8)) {
            if (!ex.mount(*this, bpb)) return false;
            root_clus = ex.root;
            return true;
        }
        const uint16_t bps = rd_le16(bpb + 11);
        const uint8_t  spc = bpb[13];
        const uint16_t rsvd = rd_le16(bpb + 14);
        const uint8_t  nfats = bpb[16];
        const uint16_t root_cnt = rd_le16(bpb + 17);
        const uint16_t fat16 = rd_le16(bpb + 22);
        const uint32_t tot16 = rd_le16(bpb + 19);
        const uint32_t tot32 = rd_le32(bpb + 32);
        const uint32_t fsz32 = rd_le32(bpb + 36);
        const uint32_t rclus = rd_le32(bpb + 44);
        if (bps != 512u || spc == 0 || (spc & (spc - 1u)) != 0 || spc > 64u) return false;
        if (rsvd == 0 || nfats == 0 || nfats > 4u || root_cnt != 0 || fat16 != 0) return false;
        if (fsz32 == 0 || rclus < 2u) return false;
        const uint32_t tot = (tot16 != 0) ? tot16 : tot32;
        const uint32_t data_start = static_cast<uint32_t>(rsvd) + static_cast<uint32_t>(nfats) * fsz32;
        if (tot <= data_start) return false;
        const uint32_t data_secs = tot - data_start;
        const uint32_t clus_cnt = data_secs / spc;
        if (clus_cnt < 16u) return false;

        bytes_per_sec  = bps;
        sec_per_clus   = spc;
        clus_size      = static_cast<uint32_t>(bps) * spc;
        rsvd_sec_cnt   = rsvd;
        num_fats       = nfats;
        fat_sz32       = fsz32;
        root_clus      = rclus;
        total_sec      = tot;
        data_start_sec = data_start;
        max_clus       = clus_cnt + 2u;
        alloc_hint     = 2u;
        mounted        = true;
        return true;
    }

    uint32_t clus_to_sec(uint32_t clus) const {
        return data_start_sec + (clus - 2u) * sec_per_clus;
    }

    uint32_t fat_get(uint32_t clus) {
        if (clus < 2u || clus >= max_clus) return kFatEoc;
        const uint32_t fat_off = clus * 4u;
        const uint32_t sec = rsvd_sec_cnt + (fat_off / 512u);
        const uint32_t off = fat_off % 512u;
        const uint8_t* p = sec_get(sec);
        if (!p) return kFatEoc;
        return rd_le32(p + off) & kFatMask;
    }

    bool count_free_clusters() {
        if (space_known) return true;
        uint32_t count = 0;
        if (ex.fat) {
            if (!ex.count_free(*this, count)) return false;
        } else {
            if (max_clus > uint64_t{fat_sz32} * 128) return false;
            for (uint32_t c = 2; c < max_clus;) {
                const uint8_t* p = sec_get(rsvd_sec_cnt + c / 128);
                if (!p) return false;
                do {
                    count += (rd_le32(p + c % 128 * 4) & kFatMask) == 0;
                    ++c;
                } while (c < max_clus && c % 128);
            }
        }
        free_clusters = count;
        space_known = true;
        return true;
    }

    bool fat_set(uint32_t clus, uint32_t val) {
        if (clus < 2u || clus >= max_clus) return false;
        space_known = false;
        const uint32_t fat_off = clus * 4u;
        const uint32_t rel_sec = fat_off / 512u;
        const uint32_t off = fat_off % 512u;
        for (uint32_t f = 0; f < num_fats; ++f) {
            const uint32_t sec = rsvd_sec_cnt + f * fat_sz32 + rel_sec;
            size_t slot = 0;
            uint8_t* p = sec_get(sec, &slot);
            if (!p) return false;
            const uint32_t old = rd_le32(p + off);
            wr_le32(p + off, (old & 0xF0000000u) | (val & kFatMask));
            cache_dirty[slot] = true;
        }
        return true;
    }

    uint32_t alloc_cluster(bool zero = true) {
        for (uint32_t pass = 0; pass < 2; ++pass) {
            const uint32_t start = (pass == 0) ? alloc_hint : 2u;
            const uint32_t end = (pass == 0) ? max_clus : alloc_hint;
            for (uint32_t c = start; c < end; ++c) {
                if (fat_get(c) == 0u) {
                    if (!fat_set(c, 0x0FFFFFFFu)) return 0;
                    if (zero && !transfer(true, clus_to_sec(c), nullptr, nullptr, clus_size)) {
                        (void)fat_set(c, 0u);
                        return 0;
                    }
                    alloc_hint = (c + 1u < max_clus) ? (c + 1u) : 2u;
                    return c;
                }
            }
        }
        return 0;
    }

    uint32_t next_write_cluster(uint32_t current, bool zero) {
        const uint32_t next = fat_get(current);
        if (next >= 2u && next < max_clus) return next;
        if (next >= 2u && next < kFatEoc) return 0;
        const uint32_t added = alloc_cluster(zero);
        return added != 0u && fat_set(current, added) ? added : 0u;
    }

    void discard_sectors(uint32_t s0, uint32_t scount) {
        if (trim_disabled || scount == 0u || blk_fd < 0) return;
        const uint32_t s1 = s0 + scount;
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (cache_valid[i] && cache_sec[i] >= s0 && cache_sec[i] < s1) {
                cache_valid[i] = false;
                cache_dirty[i] = false;
            }
        }
        const abi::BlkDiscardRange r{static_cast<uint64_t>(s0) * 512u,
                                     static_cast<uint64_t>(scount) * 512u};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(blk_fd),
                                   reinterpret_cast<uintptr_t>(&r), sizeof(r), 0, 303);
        q.flags = abi::kSqeFlagWaitReply;
        q.aux[1] = abi::kBlkDiscard;
        if (usr::call_service(*ring, q) == abi::kErrNotImpl) trim_disabled = true;
    }

    void discard_clusters(uint32_t start_clus, uint32_t count) {
        discard_sectors(clus_to_sec(start_clus), count * sec_per_clus);
    }

    void free_chain(uint32_t start_clus) {
        uint32_t c = start_clus;
        uint32_t guard = 0;
        uint32_t run_start = 0, run_len = 0;
        while (c >= 2u && c < max_clus && guard++ < max_clus) {
            const uint32_t next = fat_get(c);
            fat_set(c, 0u);
            if (run_len > 0u && c == run_start + run_len) {
                ++run_len;
            } else {
                if (run_len > 0u) discard_clusters(run_start, run_len);
                run_start = c;
                run_len = 1u;
            }
            if (next >= kFatEoc || next < 2u) break;
            c = next;
        }
        if (run_len > 0u) discard_clusters(run_start, run_len);
    }

    // Lookup a single directory component inside dir_clus (handles both VFAT LFN and 8.3).
    bool dir_lookup(uint32_t dir_clus, const char* name, size_t nlen, DirEntryLoc* out) {
        char lfn_buf[260]{};
        bool lfn_active = false;
        uint8_t lfn_cksum = 0;
        uint32_t lfn_start = 0;
        uint32_t cur_clus = dir_clus;
        uint32_t idx = 0;
        uint32_t guard = 0;
        while (cur_clus >= 2u && cur_clus < max_clus && guard++ < 4096u) {
            const uint32_t base = clus_to_sec(cur_clus);
            for (uint32_t s = 0; s < sec_per_clus; ++s) {
                uint8_t sec[512];
                if (!sec_read(base + s, sec)) return false;
                for (uint32_t off = 0; off < 512; off += 32, ++idx) {
                    const uint8_t* e = sec + off;
                    if (e[0] == 0x00u) return false;
                    if (e[0] == 0xE5u) { lfn_active = false; continue; }
                    if (e[11] == kAttrLfn) {
                        const uint8_t seq = e[0] & 0x1Fu;
                        if (e[0] & 0x40u) {
                            for (size_t k = 0; k < sizeof(lfn_buf); ++k) lfn_buf[k] = 0;
                            lfn_active = (seq >= 1 && seq <= 20);
                            lfn_cksum = e[13];
                            lfn_start = idx;
                        }
                        if (lfn_active && seq >= 1 && seq <= 20 && e[13] == lfn_cksum) {
                            const size_t pos = static_cast<size_t>(seq - 1u) * 13u;
                            static constexpr uint8_t kOffs[13] = {1,3,5,7,9, 14,16,18,20,22,24, 28,30};
                            for (size_t k = 0; k < 13; ++k) {
                                const uint16_t ch = rd_le16(e + kOffs[k]);
                                if (ch == 0x0000u || ch == 0xFFFFu) {
                                    if (pos + k < sizeof(lfn_buf)) lfn_buf[pos + k] = '\0';
                                    break;
                                }
                                if (pos + k < sizeof(lfn_buf) - 1) {
                                    lfn_buf[pos + k] = (ch < 128u) ? static_cast<char>(ch) : '?';
                                }
                            }
                        }
                        continue;
                    }
                    if (e[11] & kAttrVolumeId) { lfn_active = false; continue; }
                    char sname[16];
                    size_t slen = 0;
                    format_short_name(e, sname, &slen);
                    bool matched = name_eq_ci(sname, slen, name, nlen);
                    if (!matched && lfn_active && lfn_checksum(e) == lfn_cksum) {
                        const size_t llen = usr::cstr_len(lfn_buf);
                        matched = name_eq_ci(lfn_buf, llen, name, nlen);
                    }
                    const bool had_lfn = (lfn_active && lfn_checksum(e) == lfn_cksum);
                    lfn_active = false;
                    if (matched) {
                        out->dir_clus      = dir_clus;
                        out->entry_sec     = base + s;
                        out->entry_off     = off;
                        out->first_clus    = (static_cast<uint32_t>(rd_le16(e + 20)) << 16) | rd_le16(e + 26);
                        out->size          = rd_le32(e + 28);
                        out->attr          = e[11];
                        out->lfn_start_idx = had_lfn ? lfn_start : idx;
                        out->short_idx     = idx;
                        return true;
                    }
                }
            }
            const uint32_t next = fat_get(cur_clus);
            if (next >= kFatEoc || next < 2u) break;
            cur_clus = next;
        }
        return false;
    }

    bool resolve_path(const char* rel, size_t rlen, DirEntryLoc* out, bool* is_root) {
        *is_root = false;
        while (rlen > 0 && rel[0] == '/') { ++rel; --rlen; }
        while (rlen > 0 && rel[rlen - 1] == '/') --rlen;
        if (rlen == 0 || (rlen == 1 && rel[0] == '.')) {
            *is_root = true;
            out->dir_clus = root_clus;
            out->first_clus = root_clus;
            out->size = 0;
            out->attr = kAttrDir;
            return true;
        }
        uint32_t cur = root_clus;
        size_t p = 0;
        DirEntryLoc loc{};
        loc.first_clus = root_clus;
        while (p < rlen) {
            while (p < rlen && rel[p] == '/') ++p;
            if (p >= rlen) break;
            size_t start = p;
            while (p < rlen && rel[p] != '/') ++p;
            if (ex.fat) {
                bool found = false;
                ex.scan(*this, loc, [&](const exfat::Volume::Entry& e) {
                    if (!name_eq_ci(e.name, e.used, rel + start, p - start)) return false;
                    static_cast<exfat::File&>(loc) = e.file;
                    return found = true;
                });
                if (!found) return false;
            } else if (!dir_lookup(cur, rel + start, p - start, &loc)) return false;
            if (p < rlen) {
                if ((loc.attr & kAttrDir) == 0) return false;
                cur = (loc.first_clus >= 2u) ? loc.first_clus : root_clus;
            }
        }
        *out = loc;
        return true;
    }

    bool resolve_parent(const char* rel, size_t rlen, uint32_t* parent_clus,
                        const char** leaf, size_t* leaf_len, DirEntryLoc* parent = nullptr) {
        while (rlen > 0 && rel[0] == '/') { ++rel; --rlen; }
        while (rlen > 0 && rel[rlen - 1] == '/') --rlen;
        if (rlen == 0) return false;
        size_t last_slash = rlen;
        for (size_t i = 0; i < rlen; ++i) if (rel[i] == '/') last_slash = i;
        if (last_slash == rlen) {
            if (parent) parent->first_clus = root_clus;
            *parent_clus = root_clus;
            *leaf = rel;
            *leaf_len = rlen;
            return true;
        }
        DirEntryLoc ploc{};
        bool is_root = false;
        if (!resolve_path(rel, last_slash, &ploc, &is_root)) return false;
        if (!is_root && (ploc.attr & kAttrDir) == 0) return false;
        if (parent) *parent = ploc;
        *parent_clus = is_root ? root_clus : ((ploc.first_clus >= 2u) ? ploc.first_clus : root_clus);
        *leaf = rel + last_slash + 1;
        *leaf_len = rlen - last_slash - 1;
        return *leaf_len > 0;
    }

    // Write a directory entry at index `idx` within `dir_clus`'s cluster chain.
    bool dir_write_at(uint32_t dir_clus, uint32_t idx, const uint8_t entry[32],
                      uint32_t* out_sec = nullptr, uint32_t* out_off = nullptr) {
        const uint32_t epc = clus_size / 32u;
        const uint32_t clus_idx = idx / epc;
        const uint32_t in_clus = idx % epc;
        uint32_t c = dir_clus;
        for (uint32_t k = 0; k < clus_idx; ++k) {
            uint32_t next = fat_get(c);
            if (next >= kFatEoc || next < 2u) {
                next = alloc_cluster();
                if (next == 0) return false;
                fat_set(c, next);
            }
            c = next;
        }
        const uint32_t sec = clus_to_sec(c) + (in_clus * 32u) / 512u;
        const uint32_t off = (in_clus * 32u) % 512u;
        size_t slot = 0;
        uint8_t* p = sec_get(sec, &slot);
        if (!p) return false;
        for (size_t i = 0; i < 32; ++i) p[off + i] = entry[i];
        cache_dirty[slot] = true;
        if (out_sec) *out_sec = sec;
        if (out_off) *out_off = off;
        return true;
    }

    // Create a new file or directory entry (with VFAT LFN entries if needed).
    bool dir_add_entry(uint32_t dir_clus, const char* name, size_t nlen,
                       uint8_t attr, uint32_t first_clus, uint32_t size, DirEntryLoc* out) {
        if (nlen == 0 || nlen > 255) return false;
        uint8_t sname[11];
        bool exact = make_short_name(name, nlen, 0, sname);
        if (!exact) {
            for (uint32_t u = 1; u <= 99; ++u) {
                make_short_name(name, nlen, u, sname);
                char tmp[16];
                size_t tl = 0;
                format_short_name(sname, tmp, &tl);
                DirEntryLoc dummy{};
                if (!dir_lookup(dir_clus, tmp, tl, &dummy)) break;
            }
        }
        const uint32_t lfn_cnt = exact ? 0u : static_cast<uint32_t>((nlen + 12u) / 13u);
        const uint32_t need = lfn_cnt + 1u;

        // Find `need` contiguous free slots in dir_clus chain.
        uint32_t run_start = 0, run_len = 0, idx = 0;
        uint32_t c = dir_clus, guard = 0;
        bool found = false;
        while (c >= 2u && c < max_clus && guard++ < 4096u && !found) {
            const uint32_t base = clus_to_sec(c);
            for (uint32_t s = 0; s < sec_per_clus && !found; ++s) {
                uint8_t sec[512];
                if (!sec_read(base + s, sec)) return false;
                for (uint32_t off = 0; off < 512 && !found; off += 32, ++idx) {
                    const uint8_t b0 = sec[off];
                    if (b0 == 0x00u || b0 == 0xE5u) {
                        if (run_len == 0) run_start = idx;
                        ++run_len;
                        if (run_len >= need) { found = true; break; }
                    } else {
                        run_len = 0;
                    }
                }
            }
            if (found) break;
            const uint32_t next = fat_get(c);
            if (next >= kFatEoc || next < 2u) {
                if (run_len == 0) run_start = idx;
                found = true; // dir_write_at will extend cluster chain
                break;
            }
            c = next;
        }
        if (!found) return false;

        const uint8_t cksum = lfn_checksum(sname);
        static constexpr uint8_t kOffs[13] = {1,3,5,7,9, 14,16,18,20,22,24, 28,30};
        for (uint32_t k = 0; k < lfn_cnt; ++k) {
            const uint32_t seq = lfn_cnt - k;
            uint8_t le[32]{};
            le[0] = static_cast<uint8_t>(seq | ((k == 0) ? 0x40u : 0u));
            le[11] = kAttrLfn;
            le[13] = cksum;
            const size_t base_ch = static_cast<size_t>(seq - 1u) * 13u;
            for (size_t j = 0; j < 13; ++j) {
                uint16_t ch = 0xFFFFu;
                if (base_ch + j < nlen) ch = static_cast<uint8_t>(name[base_ch + j]);
                else if (base_ch + j == nlen) ch = 0x0000u;
                wr_le16(le + kOffs[j], ch);
            }
            if (!dir_write_at(dir_clus, run_start + k, le)) return false;
        }

        uint8_t se[32]{};
        for (int i = 0; i < 11; ++i) se[i] = sname[i];
        se[11] = attr;
        wr_le16(se + 20, static_cast<uint16_t>((first_clus >> 16) & 0xFFFFu));
        wr_le16(se + 26, static_cast<uint16_t>(first_clus & 0xFFFFu));
        wr_le32(se + 28, size);
        uint32_t esec = 0, eoff = 0;
        if (!dir_write_at(dir_clus, run_start + lfn_cnt, se, &esec, &eoff)) return false;

        out->dir_clus      = dir_clus;
        out->entry_sec     = esec;
        out->entry_off     = eoff;
        out->first_clus    = first_clus;
        out->size          = size;
        out->attr          = attr;
        out->lfn_start_idx = run_start;
        out->short_idx     = run_start + lfn_cnt;
        return true;
    }

    bool dir_mark_deleted(const DirEntryLoc& loc) {
        uint8_t del[32]{};
        del[0] = 0xE5u;
        for (uint32_t idx = loc.lfn_start_idx; idx <= loc.short_idx; ++idx) {
            if (!dir_write_at(loc.dir_clus, idx, del)) return false;
        }
        return true;
    }

    bool dir_is_empty(uint32_t dir_clus) {
        uint32_t c = dir_clus, guard = 0;
        while (c >= 2u && c < max_clus && guard++ < 4096u) {
            const uint32_t base = clus_to_sec(c);
            for (uint32_t s = 0; s < sec_per_clus; ++s) {
                uint8_t sec[512];
                if (!sec_read(base + s, sec)) return false;
                for (uint32_t off = 0; off < 512; off += 32) {
                    const uint8_t* e = sec + off;
                    if (e[0] == 0x00u) return true;
                    if (e[0] == 0xE5u || e[11] == kAttrLfn || (e[11] & kAttrVolumeId)) continue;
                    char sn[16];
                    size_t sl = 0;
                    format_short_name(e, sn, &sl);
                    if (!is_dot_or_dotdot(sn, sl)) return false;
                }
            }
            const uint32_t next = fat_get(c);
            if (next >= kFatEoc || next < 2u) break;
            c = next;
        }
        return true;
    }

    int32_t read_exfat(const DirEntryLoc& loc, uint64_t offset, char* out, uint32_t cap) {
        if (!(loc.attr & kAttrDir)) {
            const int32_t n = ex.read(*this, loc, offset, out, cap);
            return n < 0 ? static_cast<int32_t>(abi::kErrIo) : n;
        }
        uint32_t used = 0;
        bool first = true;
        auto emit = [&](char c) {
            if (offset) --offset;
            else if (used < cap) out[used++] = c;
        };
        const bool ok = ex.scan(*this, loc, [&](const exfat::Volume::Entry& e) {
            if (!first) emit(' ');
            first = false;
            for (uint32_t i = 0; i < e.used; ++i) emit(e.name[i]);
            if (e.file.attr & kAttrDir) emit('/');
            return used == cap;
        });
        return ok ? static_cast<int32_t>(used) : static_cast<int32_t>(abi::kErrIo);
    }

    size_t list_dir(uint32_t dir_clus, char* out, size_t cap) {
        char lfn_buf[260]{};
        bool lfn_active = false;
        uint8_t lfn_cksum = 0;
        size_t pos = 0;
        uint32_t c = dir_clus, guard = 0;
        while (c >= 2u && c < max_clus && guard++ < 4096u) {
            const uint32_t base = clus_to_sec(c);
            for (uint32_t s = 0; s < sec_per_clus; ++s) {
                uint8_t sec[512];
                if (!sec_read(base + s, sec)) return pos;
                for (uint32_t off = 0; off < 512; off += 32) {
                    const uint8_t* e = sec + off;
                    if (e[0] == 0x00u) return pos;
                    if (e[0] == 0xE5u) { lfn_active = false; continue; }
                    if (e[11] == kAttrLfn) {
                        const uint8_t seq = e[0] & 0x1Fu;
                        if (e[0] & 0x40u) {
                            for (size_t k = 0; k < sizeof(lfn_buf); ++k) lfn_buf[k] = 0;
                            lfn_active = (seq >= 1 && seq <= 20);
                            lfn_cksum = e[13];
                        }
                        if (lfn_active && seq >= 1 && seq <= 20 && e[13] == lfn_cksum) {
                            const size_t bp = static_cast<size_t>(seq - 1u) * 13u;
                            static constexpr uint8_t kOffs[13] = {1,3,5,7,9, 14,16,18,20,22,24, 28,30};
                            for (size_t k = 0; k < 13; ++k) {
                                const uint16_t ch = rd_le16(e + kOffs[k]);
                                if (ch == 0x0000u || ch == 0xFFFFu) {
                                    if (bp + k < sizeof(lfn_buf)) lfn_buf[bp + k] = '\0';
                                    break;
                                }
                                if (bp + k < sizeof(lfn_buf) - 1) {
                                    lfn_buf[bp + k] = (ch < 128u) ? static_cast<char>(ch) : '?';
                                }
                            }
                        }
                        continue;
                    }
                    if (e[11] & kAttrVolumeId) { lfn_active = false; continue; }
                    char sname[16];
                    size_t slen = 0;
                    format_short_name(e, sname, &slen);
                    const char* disp = sname;
                    size_t dlen = slen;
                    if (lfn_active && lfn_checksum(e) == lfn_cksum) {
                        disp = lfn_buf;
                        dlen = usr::cstr_len(lfn_buf);
                    }
                    lfn_active = false;
                    if (is_dot_or_dotdot(disp, dlen)) continue;
                    if (pos > 0 && pos + 1 < cap) out[pos++] = ' ';
                    for (size_t k = 0; k < dlen && pos + 2 < cap; ++k) out[pos++] = disp[k];
                    if ((e[11] & kAttrDir) && pos + 1 < cap) out[pos++] = '/';
                }
            }
            const uint32_t next = fat_get(c);
            if (next >= kFatEoc || next < 2u) break;
            c = next;
        }
        return pos;
    }

    // The cluster of byte `at`, 0 without one. `grow` makes the chain long enough.
    uint32_t cluster_at(DirEntryLoc& loc, uint32_t at, bool grow, bool zero = true) {
        uint32_t left = at / clus_size;
        if (loc.first_clus < 2u && (!grow || (loc.first_clus = alloc_cluster(left != 0u || zero)) == 0u)) return 0;
        const bool cached_tail = at == loc.size && loc.size != 0u && loc.tail_clus != 0u;
        uint32_t c = cached_tail ? loc.tail_clus : loc.first_clus;
        if (cached_tail) left -= (loc.size - 1u) / clus_size;
        for (; left > 0; --left) {
            uint32_t next = fat_get(c);
            if (next < 2u || next >= max_clus) {
                if (!grow || (next = alloc_cluster(left > 1u || zero)) == 0u || !fat_set(c, next)) return 0;
            }
            c = next;
        }
        return c;
    }

    // What lies behind the old end reads as zeros, what lies behind the new one is free again.
    bool resize(DirEntryLoc& loc, uint32_t size) {
        loc.tail_clus = 0;
        while (loc.size < size) {
            const uint32_t c = cluster_at(loc, loc.size, true), in = loc.size % clus_size;
            size_t slot = 0;
            uint8_t* p = c != 0u ? sec_get(clus_to_sec(c) + in / 512u, &slot) : nullptr;
            if (!p) return false;
            uint32_t n = 512u - in % 512u;
            if (n > size - loc.size) n = size - loc.size;
            for (uint32_t i = 0; i < n; ++i) p[in % 512u + i] = 0;
            cache_dirty[slot] = true;
            loc.size += n;
        }
        if (size == 0u) {
            if (loc.first_clus >= 2u) free_chain(loc.first_clus);
            loc.first_clus = 0;
        } else if (const uint32_t last = cluster_at(loc, size - 1u, false); last != 0u) {
            const uint32_t next = fat_get(last);
            if (next >= 2u && next < max_clus) {
                fat_set(last, 0x0FFFFFFFu);
                free_chain(next);
            }
        }
        loc.size = size;
        return true;
    }

    bool update_entry(const DirEntryLoc& loc, uint16_t fat_date = 0, uint16_t fat_time = 0) {
        if (loc.entry_sec == 0u) return true;
        size_t slot = 0;
        uint8_t* p = sec_get(loc.entry_sec, &slot);
        if (!p) return false;
        uint8_t* e = p + loc.entry_off;
        if (fat_date != 0) {
            if (rd_le16(e + 16) == 0) {
                wr_le16(e + 14, fat_time); // DIR_CrtTime
                wr_le16(e + 16, fat_date); // DIR_CrtDate
            }
            wr_le16(e + 18, fat_date); // DIR_LstAccDate
            wr_le16(e + 22, fat_time); // DIR_WrtTime
            wr_le16(e + 24, fat_date); // DIR_WrtDate
        }
        wr_le16(e + 20, static_cast<uint16_t>((loc.first_clus >> 16) & 0xFFFFu));
        wr_le16(e + 26, static_cast<uint16_t>(loc.first_clus & 0xFFFFu));
        wr_le32(e + 28, loc.size);
        cache_dirty[slot] = true;
        return true;
    }
};

void read_rtc_fat_datetime(abi::IoRing& ring, uint16_t* out_date, uint16_t* out_time) {
    *out_date = 0; *out_time = 0;
    const int32_t fd = usr::p9_open(ring, "/proc/rtc", abi::kOpenRead);
    if (fd < 0) return;
    char buf[32]{};
    const int32_t n = usr::p9_read(ring, fd, buf, sizeof(buf) - 1);
    usr::ring_call(ring, usr::make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 206));
    if (n <= 0) return;
    uint64_t secs = 0;
    for (int32_t i = 0; i < n && buf[i] >= '0' && buf[i] <= '9'; ++i) {
        secs = secs * 10ULL + static_cast<uint64_t>(buf[i] - '0');
    }
    if (secs < 315532800ULL) return; // < 1980-01-01
    const uint64_t days = secs / 86400u;
    const uint32_t tod = static_cast<uint32_t>(secs % 86400u);
    const uint32_t hh = tod / 3600u;
    const uint32_t mm = (tod % 3600u) / 60u;
    const uint32_t ss = tod % 60u;
    // Civil from days (Howard Hinnant, 32-bit unsigned safe for 1980..2107)
    const uint32_t z = static_cast<uint32_t>(days) + 719468u;
    const uint32_t era = z / 146097u;
    const uint32_t doe = z - era * 146097u;
    const uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    uint32_t y = yoe + era * 400u;
    const uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u);
    const uint32_t mp = (5u * doy + 2u) / 153u;
    const uint32_t d = doy - (153u * mp + 2u) / 5u + 1u;
    const uint32_t m = mp + (mp < 10u ? 3u : static_cast<uint32_t>(-9));
    if (m <= 2u) ++y;
    if (y >= 1980u && y <= 2107u) {
        *out_date = static_cast<uint16_t>((((y - 1980u) & 0x7Fu) << 9) |
                                          ((m & 0x0Fu) << 5) | (d & 0x1Fu));
        *out_time = static_cast<uint16_t>(((hh & 0x1Fu) << 11) | ((mm & 0x3Fu) << 5) | ((ss >> 1) & 0x1Fu));
    }
}

uint32_t exfat_stamp(abi::IoRing& ring) {
    uint16_t date, time;
    read_rtc_fat_datetime(ring, &date, &time);
    return ((date ? date : 0x21u) << 16) | time;
}

struct OpenFid {
    bool used;
    bool writable;
    bool is_root;
    DirEntryLoc loc;
};

constexpr uint32_t kCtlFid = 0x7FFFFFFFu; // above all open files
usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

// Whether `file` is open. With `now`, all its open files get that location, size and chain.
bool find_open(const DirEntryLoc& file, const DirEntryLoc* now = nullptr) {
    const uint32_t sec = file.entry_sec, off = file.entry_off; // file may be one of them
    const DirEntryLoc to = now ? *now : DirEntryLoc{};
    bool found = false;
    for (size_t i = 0; i < g_fids.size(); ++i) {
        OpenFid& f = g_fids[i];
        if (!f.used || f.is_root || f.loc.entry_sec != sec || f.loc.entry_off != off) continue;
        if (now) f.loc = to;
        found = true;
    }
    return found;
}

// The clusters of a file that is still open are free after its last close.
void remove_file(Fat32Fs& fs, const DirEntryLoc& file) {
    static uint32_t deleted = 0;
    DirEntryLoc gone = file;
    gone.entry_sec = 0;
    gone.entry_off = ++deleted;
    fs.dir_mark_deleted(file);
    if (!find_open(file, &gone) && file.first_clus >= 2u) fs.free_chain(file.first_clus);
}

void close_file(Fat32Fs& fs, uint32_t fid) {
    if (!g_fids.open(fid)) return;
    const OpenFid f = g_fids[fid - 1u];
    g_fids.close(fid);
    if (!fs.ex.fat && !f.is_root && f.loc.entry_sec == 0u && f.loc.first_clus >= 2u && !find_open(f.loc)) fs.free_chain(f.loc.first_clus);
}

bool is_ctl_path(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcPathView path(ring, msg);
    return path.ok() && path.len() == 4 && __builtin_memcmp(path.data(), ".ctl", 4) == 0;
}

// Stores a changed size or chain, with the time of the change.
void store_entry(Fat32Fs& fs, abi::IoRing& ring, const DirEntryLoc& loc) {
    uint16_t fdate = 0, ftime = 0;
    read_rtc_fat_datetime(ring, &fdate, &ftime);
    fs.update_entry(loc, fdate, ftime);
    find_open(loc, &loc);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, Fat32Fs::kShmSize, 0, 100));
    char* shm_buf = shm_id > 0 ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), Fat32Fs::kShmSize)) : nullptr;

    static Fat32Fs fs{};
    fs.ring = &ring;
    fs.shm_id = static_cast<uint32_t>(shm_id);
    fs.shm_buf = shm_buf;

    // Serves nothing but the volume that mount names.
    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/fat";
    const int32_t dev = args.open(ring);
    if (!shm_buf || dev < 0 || !fs.probe_and_mount(dev) || (fs.ex.fat && args.rw && !fs.ex.prepare(fs))) usr::exit(ring, 1);
    fs.blk_fd = dev;

    // op_flags=3: prefix mount + batched linked IPC chains
    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)), abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFsSpace | (args.rw ? 0u : abi::kServeReadOnly), 103);
    serve.aux[0] = static_cast<uint32_t>(fs.ex.fat ? abi::FsType::kExFat : abi::FsType::kFat32);
    const int32_t ep_root = usr::ring_call(ring, serve);

    abi::IpcMsg msg;
    for (bool ending = false;;) {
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

        constexpr uint32_t kChanges = abi::kOpenWrite | abi::kOpenCreate | abi::kOpenTrunc;
        const bool changes = op == static_cast<uint32_t>(abi::OpCode::kOpen) ? (msg.file_offset & kChanges) != 0 && !is_ctl_path(ring, msg)
                           : op == static_cast<uint32_t>(abi::OpCode::kWrite) ? msg.fid != kCtlFid
                           : op == static_cast<uint32_t>(abi::OpCode::kMkdir) || op == static_cast<uint32_t>(abi::OpCode::kUnlink) ||
                                 op == static_cast<uint32_t>(abi::OpCode::kRename) || op == static_cast<uint32_t>(abi::OpCode::kFtruncate);
        if (changes) fs.space_known = false;
        if (changes && !args.rw) {
            reply_status = abi::kErrPerm;
        } else if (fs.ex.fat && (op == static_cast<uint32_t>(abi::OpCode::kMkdir) ||
                                 op == static_cast<uint32_t>(abi::OpCode::kRename))) {
            reply_status = abi::kErrNotImpl;
        } else if (ch && ch->err < 0) {
            if (op == static_cast<uint32_t>(abi::OpCode::kClose) && use_last_fid &&
                g_fids.open(ch->fid)) {
                close_file(fs, ch->fid);
                ch->fid = 0;
            }
            reply_status = ch->err;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kOpen)) {
            usr::IpcPathView pv(ring, msg);
            if (!pv.ok()) {
                reply_status = abi::kErrInval;
                goto send_reply;
            }
            const char* rel = pv.data();
            const size_t rlen = pv.len();
            if (usr::is_fs_space(pv)) {
                reply_status = usr::open_fs_space(msg.file_offset);
            } else if (rlen == 4 && rel[0] == '.' && rel[1] == 'c' && rel[2] == 't' && rel[3] == 'l') {
                reply_status = static_cast<int32_t>(kCtlFid);
            } else {
                DirEntryLoc loc{};
                bool is_root = false;
                bool found = fs.resolve_path(rel, rlen, &loc, &is_root);
                const bool exists = found && abi::must_create(msg.file_offset);
                if (!found && (msg.file_offset & abi::kOpenCreate) != 0) {
                    uint32_t pclus = 0;
                    const char* leaf = nullptr;
                    size_t llen = 0;
                    DirEntryLoc parent{};
                    if (fs.resolve_parent(rel, rlen, &pclus, &leaf, &llen, &parent) && !is_dot_or_dotdot(leaf, llen)) {
                        if (fs.ex.fat) found = fs.ex.create(fs, parent, leaf, llen, loc, exfat_stamp(ring));
                        else found = fs.dir_add_entry(pclus, leaf, llen, kAttrArchive, 0u, 0u, &loc);
                    }
                }
                if (!found) {
                    reply_status = abi::kErrNoEnt;
                } else if (exists) {
                    reply_status = abi::kErrExists;
                } else if ((msg.file_offset & abi::kOpenWrite) != 0 &&
                           !is_root && (loc.attr & kAttrReadOnly) != 0) {
                    reply_status = abi::kErrPerm;
                } else {
                    if (!is_root && (loc.attr & kAttrDir) == 0 &&
                        (msg.file_offset & abi::kOpenWrite) != 0 &&
                        (msg.file_offset & abi::kOpenTrunc) != 0) {
                        if (fs.ex.fat) {
                            if (!fs.ex.resize(fs, loc, 0, exfat_stamp(ring))) {
                                reply_status = abi::kErrIo;
                                goto send_reply;
                            }
                            find_open(loc, &loc);
                        } else {
                            fs.resize(loc, 0);
                            store_entry(fs, ring, loc);
                        }
                    }
                    const int32_t slot = g_fids.free_slot();
                    if (slot < 0) {
                        reply_status = abi::kErrNoMem;
                    } else {
                        g_fids[slot].used = true;
                        g_fids[slot].writable = (msg.file_offset & abi::kOpenWrite) != 0;
                        g_fids[slot].is_root = is_root;
                        g_fids[slot].loc = loc;
                        reply_status = slot + 1;
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (fid == usr::kFsSpaceFid) {
                char* dst = msg.shm_id ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                reply_status = !dst ? abi::kErrInval : !fs.count_free_clusters() ? abi::kErrIo :
                    usr::read_fs_space(msg, dst,
                        {.blocks = fs.ex.fat ? fs.ex.clusters : fs.max_clus - 2,
                         .free_blocks = fs.free_clusters, .available_blocks = fs.free_clusters,
                         .block_size = fs.ex.fat ? fs.ex.sectors * 512 : fs.clus_size}, args.dev);
            } else if (fid == kCtlFid) {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (dst) {
                    reply_status = static_cast<int32_t>(usr::read_slice("ok\n", 3, msg.file_offset, dst + msg.shm_offset, msg.len));
                } else {
                    reply_status = abi::kErrInval;
                }
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else {
                    OpenFid& f = g_fids[fid - 1];
                    if (fs.ex.fat) {
                        reply_status = fs.read_exfat(f.loc, msg.file_offset, dst + msg.shm_offset, msg.len);
                    } else if (f.is_root || (f.loc.attr & kAttrDir) != 0) {
                        char lbuf[512]{};
                        const uint32_t dclus = f.is_root ? fs.root_clus
                                                         : ((f.loc.first_clus >= 2u) ? f.loc.first_clus : fs.root_clus);
                        const size_t lpos = fs.list_dir(dclus, lbuf, sizeof(lbuf));
                        size_t start = 0;
                        const size_t n = usr::read_window(lpos, msg.file_offset, msg.len, &start);
                        if (dst) {
                            for (size_t i = 0; i < n; ++i) dst[msg.shm_offset + i] = lbuf[start + i];
                            if (n < msg.len) dst[msg.shm_offset + n] = '\0';
                        }
                        reply_status = static_cast<int32_t>(n);
                    } else {
                        const uint32_t foff = msg.file_offset;
                        size_t to_read = (foff < f.loc.size) ? (f.loc.size - foff) : 0u;
                        if (to_read > msg.len) to_read = msg.len;
                        size_t copied = 0;
                        uint32_t cur_clus = f.loc.first_clus;
                        uint32_t skip_clus = foff / fs.clus_size;
                        uint32_t in_clus = foff % fs.clus_size;
                        while (skip_clus > 0 && cur_clus >= 2u && cur_clus < fs.max_clus) {
                            cur_clus = fs.fat_get(cur_clus);
                            --skip_clus;
                        }
                        while (copied < to_read && cur_clus >= 2u && cur_clus < fs.max_clus) {
                            const uint32_t sec_idx = in_clus / 512u;
                            const uint32_t sec_off = in_clus % 512u;
                            size_t chunk = 512u - sec_off;
                            if (chunk > to_read - copied) chunk = to_read - copied;
                            const uint8_t* sp = fs.sec_get(fs.clus_to_sec(cur_clus) + sec_idx);
                            if (sp && dst) {
                                for (size_t i = 0; i < chunk; ++i) {
                                    dst[msg.shm_offset + copied + i] = static_cast<char>(sp[sec_off + i]);
                                }
                            }
                            copied += chunk;
                            in_clus += static_cast<uint32_t>(chunk);
                            if (in_clus >= fs.clus_size) {
                                in_clus = 0;
                                cur_clus = fs.fat_get(cur_clus);
                            }
                        }
                        if (dst && copied < msg.len) dst[msg.shm_offset + copied] = '\0';
                        reply_status = static_cast<int32_t>(copied);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite)) {
            const uint32_t fid = msg.fid;
            if (fid == kCtlFid) {
                const char* src = msg.data;
                size_t clen = msg.len;
                if (msg.shm_id != 0) {
                    const char* cbuf = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                    if (!cbuf) { reply_status = abi::kErrInval; goto send_reply; }
                    src = cbuf + msg.shm_offset;
                } else if (clen > sizeof(msg.data)) {
                    clen = sizeof(msg.data);
                }
                if (clen >= 4 && src[0] == 's' && src[1] == 'y' && src[2] == 'n' && src[3] == 'c') {
                    reply_status = fs.fsync_all() && !fs.ex.failed ? static_cast<int32_t>(clen) : abi::kErrIo;
                } else if (clen == 7 && __builtin_memcmp(src, "unmount", 7) == 0) {
                    bool in_use = false;
                    for (size_t i = 0; i < g_fids.size(); ++i) in_use |= g_fids[i].used;
                    ending = msg.client_uid == 0 && !in_use && fs.fsync_all() && (!fs.ex.dirty || fs.ex.mark(fs, false));
                    reply_status = ending ? static_cast<int32_t>(clen) : msg.client_uid ? abi::kErrPerm : in_use ? abi::kErrBusy : abi::kErrIo;
                } else {
                    reply_status = abi::kErrInval;
                }
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else if (!g_fids[fid - 1].writable || g_fids[fid - 1].is_root ||
                       (g_fids[fid - 1].loc.attr & kAttrDir) != 0) {
                reply_status = abi::kErrPerm;
            } else {
                const char* src = msg.data;
                size_t wlen = msg.len;
                if (msg.shm_id != 0) {
                    const char* cbuf = map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len);
                    if (!cbuf) { reply_status = abi::kErrInval; goto send_reply; }
                    src = cbuf + msg.shm_offset;
                } else if (wlen > sizeof(msg.data)) {
                    wlen = sizeof(msg.data);
                }
                OpenFid& f = g_fids[fid - 1];
                if (fs.ex.fat) {
                    const uint64_t pos = (msg.reserved & abi::kIpcFlagAppend) ? f.loc.size : msg.file_offset;
                    if (fs.ex.write(fs, f.loc, pos, src, wlen, exfat_stamp(ring))) {
                        find_open(f.loc, &f.loc);
                        reply_status = static_cast<int32_t>(wlen);
                    } else reply_status = abi::kErrIo;
                    goto send_reply;
                }
                const uint32_t foff = (msg.reserved & abi::kIpcFlagAppend) ? f.loc.size : msg.file_offset;
                if (wlen > UINT32_MAX - foff) wlen = UINT32_MAX - foff; // the largest file
                const bool zero = foff < f.loc.size || foff % fs.clus_size != 0u || wlen < fs.clus_size;
                uint32_t cur_clus = 0;
                if (wlen > 0 && ((foff > f.loc.size && !fs.resize(f.loc, foff)) ||
                                 (cur_clus = fs.cluster_at(f.loc, foff, true, zero)) == 0u)) {
                    store_entry(fs, ring, f.loc);
                    reply_status = abi::kErrNoMem;
                    goto send_reply;
                }
                uint32_t in_clus = foff % fs.clus_size;
                size_t written = 0;
                uint32_t last_written = 0;
                while (written < wlen && cur_clus >= 2u && cur_clus < fs.max_clus) {
                    const uint32_t sec_idx = in_clus / 512u;
                    const uint32_t sec_off = in_clus % 512u;
                    const uint32_t sec = fs.clus_to_sec(cur_clus) + sec_idx;
                    const size_t left = wlen - written;
                    const size_t cluster_left = fs.clus_size - in_clus;
                    size_t chunk = cluster_left;
                    if (chunk > left) chunk = left;
                    uint32_t last = cur_clus;
                    if (sec_off == 0u && chunk >= 512u) {
                        chunk &= ~size_t{511u};
                        // A contiguous run can use one block request even on volumes with small clusters.
                        if (chunk == cluster_left) {
                            while (chunk + fs.clus_size <= left && chunk + fs.clus_size <= Fat32Fs::kBulk) {
                                const bool zero = foff + written + chunk < f.loc.size;
                                const uint32_t next = fs.next_write_cluster(last, zero);
                                if (next != last + 1u) break;
                                last = next;
                                chunk += fs.clus_size;
                            }
                        }
                        if (!fs.transfer(true, sec, nullptr, src + written, static_cast<uint32_t>(chunk))) {
                            reply_status = abi::kErrIo;
                            break;
                        }
                    } else {
                        if (chunk > 512u - sec_off) chunk = 512u - sec_off;
                        size_t slot = 0;
                        uint8_t* sp = fs.sec_get(sec, &slot);
                        if (!sp) { reply_status = abi::kErrIo; break; }
                        __builtin_memcpy(sp + sec_off, src + written, chunk);
                        fs.cache_dirty[slot] = true;
                    }
                    written += chunk;
                    last_written = last;
                    in_clus = last == cur_clus ? in_clus + static_cast<uint32_t>(chunk) : fs.clus_size;
                    cur_clus = last;
                    if (in_clus == fs.clus_size && written < wlen) {
                        in_clus = 0;
                        // A whole-cluster append initializes the data before it becomes visible at EOF.
                        const bool zero = wlen - written < fs.clus_size || foff + written < f.loc.size;
                        cur_clus = fs.next_write_cluster(cur_clus, zero);
                        if (cur_clus == 0u) { reply_status = abi::kErrNoMem; break; }
                    }
                }
                if (foff + static_cast<uint32_t>(written) > f.loc.size) {
                    f.loc.size = foff + static_cast<uint32_t>(written);
                    f.loc.tail_clus = last_written;
                }
                store_entry(fs, ring, f.loc);
                if (written > 0) reply_status = abi::kErrOk;
                if (reply_status == abi::kErrOk) reply_status = static_cast<int32_t>(written);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFtruncate)) {
            if (!g_fids.open(msg.fid) || !g_fids[msg.fid - 1u].writable) {
                reply_status = abi::kErrBadFd;
            } else if (OpenFid& f = g_fids[msg.fid - 1u]; f.is_root || (f.loc.attr & kAttrDir) != 0) {
                reply_status = abi::kErrInval;
            } else if (fs.ex.fat) {
                if (fs.ex.resize(fs, f.loc, msg.file_offset, exfat_stamp(ring))) find_open(f.loc, &f.loc);
                else reply_status = abi::kErrIo;
            } else {
                const uint32_t before = f.loc.size;
                if (!fs.resize(f.loc, msg.file_offset)) {
                    fs.resize(f.loc, before);
                    reply_status = abi::kErrNoMem;
                }
                store_entry(fs, ring, f.loc);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            close_file(fs, fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            usr::IpcPathView pv(ring, msg);
            uint32_t pclus = 0;
            const char* leaf = nullptr;
            size_t llen = 0;
            DirEntryLoc existing{};
            if (!pv.ok() || !fs.resolve_parent(pv.data(), pv.len(), &pclus, &leaf, &llen) || is_dot_or_dotdot(leaf, llen)) {
                reply_status = abi::kErrInval;
            } else if (fs.dir_lookup(pclus, leaf, llen, &existing)) {
                reply_status = abi::kErrInval;
            } else {
                const uint32_t nclus = fs.alloc_cluster();
                if (nclus == 0) {
                    reply_status = abi::kErrNoMem;
                } else {
                    uint8_t dot[32]{}, dotdot[32]{};
                    for (int i = 0; i < 11; ++i) { dot[i] = ' '; dotdot[i] = ' '; }
                    dot[0] = '.'; dot[11] = kAttrDir;
                    wr_le16(dot + 20, static_cast<uint16_t>((nclus >> 16) & 0xFFFFu));
                    wr_le16(dot + 26, static_cast<uint16_t>(nclus & 0xFFFFu));
                    dotdot[0] = '.'; dotdot[1] = '.'; dotdot[11] = kAttrDir;
                    const uint32_t pp = (pclus == fs.root_clus) ? 0u : pclus;
                    wr_le16(dotdot + 20, static_cast<uint16_t>((pp >> 16) & 0xFFFFu));
                    wr_le16(dotdot + 26, static_cast<uint16_t>(pp & 0xFFFFu));
                    fs.dir_write_at(nclus, 0, dot);
                    fs.dir_write_at(nclus, 1, dotdot);
                    DirEntryLoc out{};
                    if (!fs.dir_add_entry(pclus, leaf, llen, kAttrDir, nclus, 0u, &out)) {
                        fs.free_chain(nclus);
                        reply_status = abi::kErrNoMem;
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            usr::IpcPathView pv(ring, msg);
            DirEntryLoc loc{};
            bool is_root = false;
            if (!pv.ok() || !fs.resolve_path(pv.data(), pv.len(), &loc, &is_root) || is_root) {
                reply_status = abi::kErrNoEnt;
            } else if (fs.ex.fat) {
                if (loc.attr & (kAttrDir | kAttrReadOnly)) reply_status = abi::kErrPerm;
                else if (find_open(loc)) reply_status = abi::kErrBusy;
                else if (!fs.ex.resize(fs, loc, 0, exfat_stamp(ring), true)) reply_status = abi::kErrIo;
            } else if ((loc.attr & kAttrDir) != 0 && loc.first_clus >= 2u && !fs.dir_is_empty(loc.first_clus)) {
                reply_status = abi::kErrInval;
            } else {
                remove_file(fs, loc);
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            usr::IpcRenamePaths rp(ring, msg);
            if (!rp.ok()) {
                reply_status = abi::kErrInval;
            } else {
                const char* src = rp.src();
                const size_t slen = rp.slen();
                const char* dst = rp.dst();
                const size_t dlen = rp.dlen();
                DirEntryLoc sloc{};
                bool sroot = false;
                uint32_t dp = 0;
                const char* dleaf = nullptr;
                size_t dleaf_len = 0;
                if (!fs.resolve_path(src, slen, &sloc, &sroot) || sroot ||
                    !fs.resolve_parent(dst, dlen, &dp, &dleaf, &dleaf_len) || is_dot_or_dotdot(dleaf, dleaf_len)) {
                    reply_status = abi::kErrNoEnt;
                } else {
                    DirEntryLoc old{};
                    if (fs.dir_lookup(dp, dleaf, dleaf_len, &old) && (old.entry_sec != sloc.entry_sec || old.entry_off != sloc.entry_off)) {
                        if ((old.attr & kAttrDir) != 0 && old.first_clus >= 2u && !fs.dir_is_empty(old.first_clus)) {
                            reply_status = abi::kErrInval;
                            goto send_reply;
                        }
                        remove_file(fs, old);
                    }
                    DirEntryLoc nloc{};
                    if (!fs.dir_add_entry(dp, dleaf, dleaf_len, sloc.attr, sloc.first_clus, sloc.size, &nloc)) {
                        reply_status = abi::kErrNoMem;
                    } else {
                        fs.dir_mark_deleted(sloc);
                        find_open(sloc, &nloc);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat) && msg.fid == kCtlFid) {
            reply_status = 4 << 28;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            DirEntryLoc loc{};
            bool is_root = false, found = false;
            if (g_fids.open(msg.fid)) {
                OpenFid& f = g_fids[msg.fid - 1];
                is_root = f.is_root;
                loc = f.loc;
                found = true;
            } else if (msg.fid == 0) {
                found = pv.ok() && fs.resolve_path(pv.data(), pv.len(), &loc, &is_root);
            }
            if (!found) {
                reply_status = abi::kErrNoEnt;
            } else {
                const uint32_t kind = (is_root || (loc.attr & kAttrDir) != 0) ? 2u : 1u;
                // StatInfo has 32-bit sizes. Do not wrap a large exFAT file to a short one.
                const uint32_t size = kind == 2u ? 0u : loc.size > 0xffffffffu ? 0xffffffffu : static_cast<uint32_t>(loc.size);
                abi::StatInfo st{};
                st.inode = loc.first_clus;
                st.kind = kind;
                st.size = size;
                st.blocks = size / 512u + ((size & 511u) != 0);
                if (msg.shm_id != 0 && (msg.reserved & abi::kIpcFlagPathShm) == 0) {
                    char* dst = map_client_shm(ring, msg.shm_id, msg.shm_offset, sizeof(st));
                    if (dst) {
                        const auto* s = reinterpret_cast<const uint8_t*>(&st);
                        for (size_t i = 0; i < sizeof(st); ++i) dst[msg.shm_offset + i] = static_cast<char>(s[i]);
                    }
                }
                reply_status = static_cast<int32_t>((kind << 28) | (size & 0x0FFFFFFFu));
            }
        } else {
            reply_status = abi::kErrNotImpl;
        }

    send_reply:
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
        if (ending) usr::exit(ring, 0);
    }
}
