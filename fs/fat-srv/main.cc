// FAT12, FAT16 and FAT32 filesystem server with VFAT long names, and exFAT
// Copyright (C) 2026-2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/access.h"
#include "common/blk_link.h"
#include "common/fs_space.h"
#include "common/lru_cache.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/pm_hook.h"
#include "common/ring_client.h"
#include "common/stat_reply.h"
#include "common/vec.h"
#include "abi/endian.h"
#include "fs/fat.h"
#include "exfat_write.h"
#include "read_run.h"

namespace {

using namespace fat;
using abi::rd_le16;
using abi::rd_le32;
using abi::wr_le16;
using abi::wr_le32;

using usr::map_client_shm;

bool same_name(const char* a, size_t alen, const char* b, size_t blen) { return upcase::same_name(a, alen, b, blen, upcase::upper); }

// The units of a long name; false if a volume cannot have it.
bool long_name(const char* name, size_t len, usr::Vec<uint16_t>& out) {
    bool ok = true;
    out.clear();
    return utf8::to_utf16(name, len, [&](uint16_t c) { ok = ok && upcase::is_name_char(c) && out.push(c); }) && ok && !out.empty() && out.size() <= 255u;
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
        if (utf8::is_tail(name[i])) continue; // one "_" for a character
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
            if (utf8::is_tail(name[i])) continue;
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

struct Fat32Fs : Geometry {
    exfat::WritableVolume ex;
    abi::IoRing* ring;
    int32_t  blk_fd;
    uint32_t shm_id;
    char*    shm_buf;
    usr::BlkLink link; // a new blk-srv gets the writes its predecessor may have lost

    uint32_t alloc_hint;
    bool     mounted;
    bool     trim_disabled;
    bool space_known;
    uint32_t free_clusters;

    // Write-back cache of sectors at the start of the shared memory; the window for file data follows.
    usr::BlockLruCache cache;
    uint32_t bulk_at;
    bool write_lost; // a sector could not be written when its slot was needed; the next fsync says so
    bool metadata_failed = false; // an uncertain legacy FAT update makes later writes and fsync fail

    // Whole sectors of file data share a bulk transfer window. The extra
    // SHM window never aliases the metadata slots above.
#if __SIZEOF_POINTER__ == 8 && !defined(__sparc__) && !defined(__mips__)
    static constexpr uint32_t kBulk = 262144;
#else
    static constexpr uint32_t kBulk = 65536;
#endif

    // As many sectors as the memory of the machine allows.
    bool init_buffers() {
        uint32_t slots = usr::calc_scaled_slots(usr::query_system_ram_bytes(*ring), 512, 1, 32 * 512, 1u << 20);
        for (; slots >= 32; slots /= 2) {
            bulk_at = static_cast<uint32_t>(usr::BlockLruCache::required_bytes(slots, 512));
            const int32_t id = usr::ring_call(*ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, bulk_at + kBulk, 0, 100));
            if (id <= 0) continue;
            shm_id = static_cast<uint32_t>(id);
            shm_buf = reinterpret_cast<char*>(usr::shm_map(*ring, shm_id, bulk_at + kBulk));
            return shm_buf && cache.init_buffer(shm_buf, bulk_at, slots, 512);
        }
        return false;
    }

    uint32_t slot_at(size_t slot) const { return static_cast<uint32_t>(reinterpret_cast<const char*>(cache.slot_data(static_cast<uint32_t>(slot))) - shm_buf); }

    // Never read past a cached sector: it may hold a newer partial write.
    // Fill the cache from each run so repeated reads still stay local.
    bool read_sectors(uint32_t sec, char* dst, uint32_t len) {
        const char* buf = shm_buf + bulk_at;
        while (len) {
            const uint32_t slot = cache.lookup(sec);
            uint32_t n = 512;
            if (slot != usr::kCacheNil) {
                __builtin_memcpy(dst, cache.slot_data(slot), n);
            } else {
                while (n < len && n < kBulk && cache.peek(sec + n / 512) == usr::kCacheNil) n += 512;
                if (!sec_io(false, sec, bulk_at, n)) return false;
                __builtin_memcpy(dst, buf, n);
                if (n / 512 < cache.slot_count()) {
                    for (uint32_t i = 0; i < n; i += 512) {
                        const uint32_t at = cache_pick(sec + i / 512, nullptr);
                        if (at == usr::kCacheNil) break;
                        __builtin_memcpy(cache.slot_data(at), buf + i, 512);
                    }
                }
            }
            dst += n;
            sec += n / 512;
            len -= n;
        }
        return true;
    }

    bool transfer(bool write, uint32_t sec, char* dst, const char* src, uint32_t len) {
        if (!write) return read_sectors(sec, dst, len);
        for (uint32_t i = 0; i < len / 512; ++i) {
            const uint32_t slot = cache.peek(sec + i);
            if (slot == usr::kCacheNil) continue;
            if (cache.is_dirty(slot) && !sec_io(true, sec + i, slot_at(slot))) return false;
            cache.invalidate(sec + i);
        }
        char* buf = shm_buf + bulk_at;
        while (len) {
            const uint32_t n = len < kBulk ? len : kBulk;
            if (src) __builtin_memcpy(buf, src, n);
            else __builtin_memset(buf, 0, n);
            if (!sec_io(true, sec, bulk_at, n)) return false;
            if (src) src += n;
            sec += n / 512;
            len -= n;
        }
        return true;
    }

    bool sec_io(bool is_write, uint32_t sec, uint32_t at, uint32_t len = 512) {
        abi::Sqe sq = usr::make_sqe(is_write ? abi::OpCode::kWrite : abi::OpCode::kRead,
                                    static_cast<uint32_t>(blk_fd), 0, len, 0, is_write ? 301 : 300);
        sq.flags = abi::kSqeFlagShm | (is_write ? abi::kSqeFlagWaitReply : 0u);
        sq.aux[0] = shm_id;
        sq.offset = at;
        sq.aux[1] = static_cast<uint64_t>(sec) << 9;
        const int32_t r = link.io(sq, is_write ? reinterpret_cast<const uint8_t*>(shm_buf) + at : nullptr);
        // The block server keeps the sector in its write-back cache; fsync_all() flushes
        // the whole cache and the drive once. Flushing here made every evicted 512-byte
        // sector rewrite its whole 4 KiB page.
        return r == static_cast<int32_t>(len);
    }

    uint32_t cache_pick(uint32_t sec, bool* hit) {
        return cache.insert_or_acquire(sec, [&](uint64_t old, uint8_t* data) {
            if (sec_io(true, static_cast<uint32_t>(old), static_cast<uint32_t>(reinterpret_cast<char*>(data) - shm_buf))) return true;
            write_lost = true;
            metadata_failed = true;
            if (ex.fat) ex.failed = true;
            return false;
        }, hit);
    }

    uint8_t* sec_get(uint32_t sec, uint32_t* slot_out = nullptr) {
        bool hit = false;
        const uint32_t slot = cache_pick(sec, &hit);
        if (slot == usr::kCacheNil) return nullptr;
        if (!hit && !sec_io(false, sec, slot_at(slot))) {
            cache.invalidate(sec);
            return nullptr;
        }
        if (slot_out) *slot_out = slot;
        return cache.slot_data(slot);
    }

    bool sec_read(uint32_t sec, uint8_t out[512]) {
        const uint8_t* p = sec_get(sec);
        if (!p) return false;
        __builtin_memcpy(out, p, 512);
        return true;
    }

    bool sec_write(uint32_t sec, const uint8_t in[512]) {
        const uint32_t slot = cache_pick(sec, nullptr);
        if (slot == usr::kCacheNil) return false;
        uint8_t* const dst = cache.slot_data(slot);
        if (in != dst) __builtin_memcpy(dst, in, 512);
        cache.mark_dirty(slot);
        return true;
    }

    bool fsync_all() {
        bool ok = !write_lost;
        write_lost = false;
        usr::BlkBatchReq reqs[abi::kRingCapacity - 1]{};
        uint32_t slots[abi::kRingCapacity - 1]{};
        size_t n = 0;
        const auto write_out = [&] {
            const bool all = link.batch(shm_id, reinterpret_cast<const uint8_t*>(shm_buf), reqs, n);
            for (size_t k = 0; k < n; ++k) {
                if (all || sec_io(true, static_cast<uint32_t>(cache.slot_key(slots[k])), reqs[k].shm_offset)) cache.mark_flushed(slots[k]);
                else ok = false;
            }
            n = 0;
        };
        for (uint32_t i = 0; i < cache.slot_count() && cache.stats().dirty_slots > n; ++i) {
            if (!cache.is_dirty(i)) continue;
            slots[n] = i;
            reqs[n++] = usr::BlkBatchReq{true, slot_at(i), cache.slot_key(i) << 9, 512u};
            if (n == sizeof(slots) / sizeof(slots[0])) write_out();
        }
        write_out();
        abi::Sqe sync = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd), 0, 0, 0, 302);
        sync.flags = abi::kSqeFlagShm;
        sync.aux[0] = shm_id;
        sync.aux[1] = abi::kBlkSyncDrive;
        return link.flush(sync) >= 0 && ok && !metadata_failed;
    }

    bool probe_and_mount(int32_t fd) {
        blk_fd = fd;
        uint8_t bpb[512]{};
        if (!sec_read(0, bpb)) return false;
        if (rd_le16(bpb + kBootSignature) != 0xAA55u) return false;
        if (!__builtin_memcmp(bpb + exfat::kBsFsName, exfat::kFsName, exfat::kFsNameSize)) {
            if (!ex.mount(*this, bpb)) return false;
            root_clus = ex.root;
            // A damaged table leaves only names of ASCII to be made.
            static usr::Vec<exfat::Fold> folds;
            if (ex.read_folds(*this, [](exfat::Fold f) { return folds.push(f); })) {
                ex.folds = folds.data();
                ex.fold_count = static_cast<uint32_t>(folds.size());
                ex.has_folds = true;
            }
            return true;
        }
        if (!parse(bpb)) return false;
        alloc_hint = 2u;
        mounted = true;
        return true;
    }

    // Bytes of FAT copy `fat` at `off`; a 12-bit entry may lie across two sectors.
    bool fat_io(bool write, uint32_t fat, uint32_t off, uint8_t* bytes, uint32_t n) {
        for (uint32_t take = 0; n != 0u; off += take, bytes += take, n -= take) {
            uint32_t slot = 0;
            uint8_t* const p = sec_get(rsvd_sec_cnt + fat * fat_sz + off / 512u, &slot);
            if (!p) return false;
            take = 512u - off % 512u < n ? 512u - off % 512u : n;
            if (write) {
                __builtin_memcpy(p + off % 512u, bytes, take);
                cache.mark_dirty(slot);
            } else __builtin_memcpy(bytes, p + off % 512u, take);
        }
        return true;
    }

    bool fat_read(uint32_t clus, uint32_t& val) {
        uint8_t b[4]{};
        if (!fat_io(false, 0, fat_entry_off(clus), b, fat_entry_len())) return false;
        val = fat_decode(clus, rd_le32(b));
        return true;
    }

    uint32_t fat_get(uint32_t clus) {
        uint32_t val = 0;
        return clus >= 2u && clus < max_clus && fat_read(clus, val) ? val : kEoc;
    }

    bool count_free_clusters() {
        if (space_known) return true;
        uint32_t count = 0;
        if (ex.fat) {
            if (!ex.count_free(*this, count)) return false;
        } else {
            if (!fat_holds_all()) return false;
            for (uint32_t c = 2, val = 0; fat_bits != 32u && c < max_clus; ++c) {
                if (!fat_read(c, val)) return false;
                count += val == 0u;
            }
            for (uint32_t c = 2; fat_bits == 32u && c < max_clus;) {
                const uint8_t* p = sec_get(rsvd_sec_cnt + c / 128);
                if (!p) return false;
                do {
                    count += (rd_le32(p + c % 128 * 4) & kEntryMask) == 0;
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
        const bool ok = fat_write(clus, val);
        if (!ok) metadata_failed = true;
        return ok;
    }
    bool fat_write(uint32_t clus, uint32_t val) {
        space_known = false;
        if (uint8_t* const info = fs_info ? sec_get(fs_info) : nullptr) {
            if (is_info_sector(info)) {
                wr_le32(info + kInfoFree, kInfoUnknown); // free clusters: unknown from now on
                if (!sec_write(fs_info, info)) return false;
            }
            fs_info = 0;
        }
        const uint32_t off = fat_entry_off(clus), len = fat_entry_len();
        for (uint32_t f = 0; f < num_fats; ++f) {
            uint8_t b[4]{};
            if (!fat_io(false, f, off, b, len)) return false;
            wr_le32(b, fat_encode(clus, rd_le32(b), val));
            if (!fat_io(true, f, off, b, len)) return false;
        }
        return true;
    }

    uint32_t alloc_cluster(bool zero = true) {
        for (uint32_t pass = 0; pass < 2; ++pass) {
            const uint32_t start = (pass == 0) ? alloc_hint : 2u;
            const uint32_t end = (pass == 0) ? max_clus : alloc_hint;
            for (uint32_t c = start; c < end; ++c) {
                if (fat_get(c) == 0u) {
                    if (!fat_set(c, kLast)) return 0;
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
        if (next >= 2u && next < kEoc) return 0;
        const uint32_t added = alloc_cluster(zero);
        return added != 0u && fat_set(current, added) ? added : 0u;
    }

    void discard_sectors(uint32_t s0, uint32_t scount) {
        if (trim_disabled || scount == 0u || blk_fd < 0) return;
        const uint32_t s1 = s0 + scount;
        cache.invalidate_if([&](uint64_t sec) { return sec >= s0 && sec < s1; });
        const abi::BlkDiscardRange r{static_cast<uint64_t>(s0) * 512u,
                                     static_cast<uint64_t>(scount) * 512u};
        abi::Sqe q = usr::make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(blk_fd),
                                   reinterpret_cast<uintptr_t>(&r), sizeof(r), 0, 303);
        q.flags = abi::kSqeFlagWaitReply;
        q.aux[1] = abi::kBlkDiscard;
        if (link.io(q, nullptr) == abi::kErrNotImpl) trim_disabled = true;
    }

    void discard_clusters(uint32_t start_clus, uint32_t count) {
        discard_sectors(clus_to_sec(start_clus), count * sec_per_clus);
    }

    bool free_chain(uint32_t start_clus) {
        uint32_t c = start_clus;
        uint32_t guard = 0;
        uint32_t run_start = 0, run_len = 0;
        while (c >= 2u && c < max_clus && guard++ < max_clus) {
            const uint32_t next = fat_get(c);
            if (!fat_set(c, 0u)) return false;
            if (run_len > 0u && c == run_start + run_len) {
                ++run_len;
            } else {
                if (run_len > 0u) discard_clusters(run_start, run_len);
                run_start = c;
                run_len = 1u;
            }
            if (next >= kEoc || next < 2u) break;
            c = next;
        }
        if (run_len > 0u) discard_clusters(run_start, run_len);
        return true;
    }

    // The sectors of a directory in order: those of its cluster chain, or of the fixed root of FAT12 and FAT16.
    struct DirSectors {
        Fat32Fs& fs;
        uint32_t clus;
        uint32_t at = 0, guard = 0;
        bool ended = false; // at the end mark of a chain, which may grow

        uint32_t next() {
            if (clus < 2u) return fs.root_entries != 0u && at * 16u < fs.root_entries ? fs.root_sec + at++ : 0u;
            if (clus >= fs.max_clus) return 0;
            if (at == fs.sec_per_clus) {
                const uint32_t link = fs.fat_get(clus);
                ended = link >= kEoc || link < 2u;
                if (ended || link >= fs.max_clus || ++guard >= fs.max_clus) return 0;
                clus = link;
                at = 0;
            }
            return fs.clus_to_sec(clus) + at++;
        }
    };

    // Entries a directory can have: the fixed root cannot grow.
    uint32_t dir_capacity(uint32_t dir_clus) const { return dir_clus < 2u ? root_entries : UINT32_MAX; }

    // Lookup a single directory component inside dir_clus (handles both VFAT LFN and 8.3).
    bool dir_lookup(uint32_t dir_clus, const char* name, size_t nlen, DirEntryLoc* out) {
        LongName lfn;
        uint32_t idx = 0;
        DirSectors dir{*this, dir_clus};
        for (uint32_t at; (at = dir.next()) != 0u;) {
            uint8_t sec[512];
            if (!sec_read(at, sec)) return false;
            for (uint32_t off = 0; off < 512; off += 32, ++idx) {
                const uint8_t* e = sec + off;
                if (e[0] == 0x00u) return false;
                if (e[0] == kDirFree) { lfn.clear(); continue; }
                if (e[11] == kAttrLfn) {
                    (void)lfn.add(e, idx);
                    continue;
                }
                if (e[11] & kAttrVolumeId) { lfn.clear(); continue; }
                char sname[kShortText];
                const size_t slen = format_short_name(e, sname);
                const bool had_lfn = lfn.belongs_to(e);
                const bool matched = same_name(sname, slen, name, nlen) || (had_lfn && same_name(lfn.text, lfn.length(), name, nlen));
                lfn.clear();
                if (matched) {
                    out->dir_clus      = dir_clus;
                    out->entry_sec     = at;
                    out->entry_off     = off;
                    out->first_clus    = entry_clus(e);
                    out->size          = rd_le32(e + 28);
                    out->attr          = e[11];
                    out->lfn_start_idx = had_lfn ? lfn.start : idx;
                    out->short_idx     = idx;
                    return true;
                }
            }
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
                    if (!ex.same_name(e.name, e.used, rel + start, p - start)) return false;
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

    // Entry `idx` of a directory. `grow` gives a chain the clusters up to it.
    uint8_t* dir_entry(uint32_t dir_clus, uint32_t idx, bool grow, uint32_t* slot, uint32_t* out_sec = nullptr) {
        if (idx >= dir_capacity(dir_clus)) return nullptr;
        const uint32_t epc = clus_size / 32u;
        uint32_t c = dir_clus;
        for (uint32_t k = 0; dir_clus >= 2u && k < idx / epc; ++k) {
            uint32_t next = fat_get(c);
            if (next >= kEoc || next < 2u) {
                next = grow ? alloc_cluster() : 0u;
                if (next == 0 || !fat_set(c, next)) return nullptr;
            }
            c = next;
        }
        const uint32_t sec = (dir_clus >= 2u ? clus_to_sec(c) + idx % epc / 16u : root_sec + idx / 16u);
        uint8_t* const p = sec_get(sec, slot);
        if (out_sec) *out_sec = sec;
        return p ? p + idx % 16u * 32u : nullptr;
    }

    bool dir_write_at(uint32_t dir_clus, uint32_t idx, const uint8_t entry[32],
                      uint32_t* out_sec = nullptr, uint32_t* out_off = nullptr) {
        uint32_t slot = 0;
        uint8_t* const p = dir_entry(dir_clus, idx, true, &slot, out_sec);
        if (!p) return false;
        __builtin_memcpy(p, entry, 32);
        cache.mark_dirty(slot);
        if (out_off) *out_off = idx % 16u * 32u;
        return true;
    }

    // Create a new file or directory entry (with VFAT LFN entries if needed).
    bool dir_add_entry(uint32_t dir_clus, const char* name, size_t nlen,
                       uint8_t attr, uint32_t first_clus, uint32_t size, DirEntryLoc* out) {
        usr::Vec<uint16_t> units;
        if (!long_name(name, nlen, units)) return false;
        uint8_t sname[11];
        bool exact = make_short_name(name, nlen, 0, sname);
        if (!exact) {
            // After a few numbers in order they start from a hash of the name, as similar names are often many.
            uint32_t hash = 2166136261u;
            for (size_t i = 0; i < nlen; ++i) hash = (hash ^ static_cast<uint8_t>(name[i])) * 16777619u;
            for (uint32_t u = 1;; ++u) {
                make_short_name(name, nlen, u < 5 ? u : 100000 + (hash + u) % 900000, sname);
                char tmp[kShortText];
                const size_t tl = format_short_name(sname, tmp);
                DirEntryLoc dummy{};
                if (!dir_lookup(dir_clus, tmp, tl, &dummy)) break;
            }
        }
        const uint32_t lfn_cnt = exact ? 0u : static_cast<uint32_t>((units.size() + kLfnChars - 1u) / kLfnChars);
        const uint32_t need = lfn_cnt + 1u;

        // Find `need` contiguous free slots in dir_clus chain.
        uint32_t run_start = 0, run_len = 0, idx = 0;
        const uint32_t capacity = dir_capacity(dir_clus);
        bool found = false;
        DirSectors dir{*this, dir_clus};
        for (uint32_t at; !found && (at = dir.next()) != 0u;) {
            uint8_t sec[512];
            if (!sec_read(at, sec)) return false;
            for (uint32_t off = 0; off < 512 && idx < capacity; off += 32, ++idx) {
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
        if (!found && dir.ended) {
            if (run_len == 0) run_start = idx;
            found = true; // dir_write_at will extend cluster chain
        }
        if (!found) return false;

        const uint8_t cksum = lfn_checksum(sname);
        for (uint32_t k = 0; k < lfn_cnt; ++k) {
            const uint32_t seq = lfn_cnt - k;
            uint8_t le[32]{};
            le[0] = static_cast<uint8_t>(seq | ((k == 0) ? 0x40u : 0u));
            le[11] = kAttrLfn;
            le[13] = cksum;
            const size_t base_ch = static_cast<size_t>(seq - 1u) * 13u;
            for (size_t j = 0; j < 13; ++j) {
                uint16_t ch = 0xFFFFu;
                if (base_ch + j < units.size()) ch = units[base_ch + j];
                else if (base_ch + j == units.size()) ch = 0x0000u;
                wr_le16(le + kLfnAt[j], ch);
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
            if (!dir_write_at(loc.dir_clus, idx, del)) {
                metadata_failed = true;
                return false;
            }
        }
        return true;
    }

    // In a directory without room, the new name takes the entries of the old one, which stays if they do not suffice.
    bool dir_rename_in_place(const DirEntryLoc& src, const char* name, size_t nlen, DirEntryLoc* out) {
        usr::Vec<uint8_t> kept;
        for (uint32_t idx = src.lfn_start_idx, slot = 0; idx <= src.short_idx; ++idx) {
            const uint8_t* const p = dir_entry(src.dir_clus, idx, false, &slot);
            if (!p || !kept.append(p, 32)) return false;
        }
        if (!dir_mark_deleted(src)) return false;
        if (dir_add_entry(src.dir_clus, name, nlen, src.attr, src.first_clus, src.size, out)) return true;
        for (uint32_t i = 0; i * 32u < kept.size(); ++i) dir_write_at(src.dir_clus, src.lfn_start_idx + i, kept.data() + i * 32u);
        return false;
    }

    bool dir_is_empty(uint32_t dir_clus) {
        DirSectors dir{*this, dir_clus};
        for (uint32_t at; (at = dir.next()) != 0u;) {
            uint8_t sec[512];
            if (!sec_read(at, sec)) return false;
            for (uint32_t off = 0; off < 512; off += 32) {
                const uint8_t* e = sec + off;
                if (e[0] == 0x00u) return true;
                if (e[0] == 0xE5u || e[11] == kAttrLfn || (e[11] & kAttrVolumeId)) continue;
                char sn[kShortText];
                const size_t sl = format_short_name(e, sn);
                if (!is_dot_or_dotdot(sn, sl)) return false;
            }
        }
        return true;
    }

    bool is_empty(const DirEntryLoc& dir) {
        return ex.fat ? ex.empty(*this, dir) : dir.first_clus < 2u || dir_is_empty(dir.first_clus);
    }

    // The ".." of a directory, which is 0 for the root
    bool set_parent(uint32_t dir_clus, uint32_t parent) {
        if (dir_clus < 2u) return true;
        uint32_t slot = 0;
        uint8_t* const p = sec_get(clus_to_sec(dir_clus), &slot);
        if (!p) {
            metadata_failed = true;
            return false;
        }
        if (p[32] != '.' || p[33] != '.') return true;
        if (parent == root_clus) parent = 0;
        wr_le16(p + 32 + 20, static_cast<uint16_t>(parent >> 16));
        wr_le16(p + 32 + 26, static_cast<uint16_t>(parent));
        cache.mark_dirty(slot);
        return true;
    }

    bool list_exfat(const DirEntryLoc& loc, usr::DirText& out) {
        return ex.scan(*this, loc, [&](const exfat::Volume::Entry& e) {
            out.add(e.name, e.used, (e.file.attr & kAttrDir) != 0);
            return false;
        });
    }

    bool list_dir(uint32_t dir_clus, usr::DirText& out) {
        LongName lfn;
        DirSectors dir{*this, dir_clus};
        for (uint32_t at; (at = dir.next()) != 0u;) {
            uint8_t sec[512];
            if (!sec_read(at, sec)) return false;
            for (uint32_t off = 0; off < 512; off += 32) {
                const uint8_t* e = sec + off;
                if (e[0] == 0x00u) return true;
                if (e[0] == kDirFree) { lfn.clear(); continue; }
                if (e[11] == kAttrLfn) {
                    (void)lfn.add(e, 0);
                    continue;
                }
                if (e[11] & kAttrVolumeId) { lfn.clear(); continue; }
                char sname[kShortText];
                const size_t slen = format_short_name(e, sname);
                const bool is_long = lfn.belongs_to(e);
                const char* const disp = is_long ? lfn.text : sname;
                const size_t dlen = is_long ? lfn.length() : slen;
                lfn.clear();
                if (!is_dot_or_dotdot(disp, dlen)) out.add(disp, dlen, (e[11] & kAttrDir) != 0);
            }
        }
        return true;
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

    // What lies behind the old end reads as zeros, what lies behind the new one is free again:
    // the caller stores loc also after an error, so that no entry keeps freed clusters.
    bool resize(DirEntryLoc& loc, uint32_t size) {
        loc.tail_clus = 0;
        while (loc.size < size) {
            const uint32_t c = cluster_at(loc, loc.size, true), in = loc.size % clus_size;
            uint32_t slot = 0;
            uint8_t* p = c != 0u ? sec_get(clus_to_sec(c) + in / 512u, &slot) : nullptr;
            if (!p) return false;
            uint32_t n = 512u - in % 512u;
            if (n > size - loc.size) n = size - loc.size;
            for (uint32_t i = 0; i < n; ++i) p[in % 512u + i] = 0;
            cache.mark_dirty(slot);
            loc.size += n;
            loc.tail_clus = c;
        }
        if (size == 0u) {
            const uint32_t first = loc.first_clus;
            loc.first_clus = loc.size = 0;
            return first < 2u || free_chain(first);
        }
        const uint32_t last = cluster_at(loc, size - 1u, false), next = last != 0u ? fat_get(last) : 0u;
        loc.size = size;
        return next < 2u || next >= max_clus || (fat_set(last, kLast) && free_chain(next));
    }

    // The times of an entry, for the one that takes its place.
    bool keep_times(const uint8_t from[32], const DirEntryLoc& to) {
        uint32_t slot = 0;
        uint8_t* const p = sec_get(to.entry_sec, &slot);
        if (!p) {
            metadata_failed = true;
            return false;
        }
        __builtin_memcpy(p + to.entry_off + 13, from + 13, 7);
        __builtin_memcpy(p + to.entry_off + 22, from + 22, 4);
        cache.mark_dirty(slot);
        return true;
    }

    bool update_entry(const DirEntryLoc& loc, uint16_t fat_date = 0, uint16_t fat_time = 0) {
        if (loc.entry_sec == 0u) return true;
        uint32_t slot = 0;
        uint8_t* p = sec_get(loc.entry_sec, &slot);
        if (!p) {
            metadata_failed = true;
            return false;
        }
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
        cache.mark_dirty(slot);
        return true;
    }
};

void read_rtc_fat_datetime(abi::IoRing& ring, uint16_t* out_date, uint16_t* out_time) {
    encode_time(usr::realtime_sec(ring), out_date, out_time);
}

uint32_t exfat_stamp(abi::IoRing& ring) {
    return exfat::encode_timestamp(usr::realtime_sec(ring), 0x21u);
}

struct OpenFid {
    bool used;
    bool writable;
    bool is_root;
    DirEntryLoc loc;
    uint32_t last_clus_idx;
    uint32_t last_clus;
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
        if (now) {
            f.loc = to;
            f.last_clus_idx = 0;
            f.last_clus = 0;
        }
        found = true;
    }
    return found;
}

bool free_clusters(Fat32Fs& fs, const DirEntryLoc& file) {
    if (fs.ex.fat) return fs.ex.release(fs, file);
    return file.first_clus < 2u || fs.free_chain(file.first_clus);
}

// For a file without a name any more. If it is still open, its clusters are free after the last close.
bool forget_file(Fat32Fs& fs, const DirEntryLoc& file) {
    static uint32_t deleted = 0;
    DirEntryLoc gone = file;
    gone.entry_sec = 0;
    gone.entry_off = ++deleted;
    return find_open(file, &gone) || free_clusters(fs, file);
}

bool close_file(Fat32Fs& fs, uint32_t fid) {
    if (!g_fids.open(fid)) return true;
    const OpenFid f = g_fids[fid - 1u];
    g_fids.close(fid);
    return f.is_root || f.loc.entry_sec != 0u || find_open(f.loc) || free_clusters(fs, f.loc);
}

bool is_ctl_path(abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcPathView path(ring, msg);
    return path.ok() && path.len() == 4 && __builtin_memcmp(path.data(), ".ctl", 4) == 0;
}

// Stores a changed size or chain, with the time of the change.
bool store_entry(Fat32Fs& fs, abi::IoRing& ring, const DirEntryLoc& loc) {
    uint16_t fdate = 0, ftime = 0;
    read_rtc_fat_datetime(ring, &fdate, &ftime);
    const bool ok = fs.update_entry(loc, fdate, ftime);
    find_open(loc, &loc);
    return ok;
}

int32_t make_directory(Fat32Fs& fs, abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcPathView path(ring, msg);
    if (!path.ok()) return abi::kErrInval;
    DirEntryLoc parent{}, made{};
    bool is_root = false;
    if (fs.resolve_path(path.data(), path.len(), &made, &is_root)) return abi::kErrExists;
    uint32_t parent_clus = 0;
    const char* leaf = nullptr;
    size_t len = 0;
    if (!fs.resolve_parent(path.data(), path.len(), &parent_clus, &leaf, &len, &parent)) return abi::kErrNoEnt;
    if (is_dot_or_dotdot(leaf, len)) return abi::kErrInval;
    if (fs.ex.fat) {
        const int32_t status = fs.ex.create(fs, parent, leaf, len, made, exfat_stamp(ring), true);
        find_open(parent, &parent); // it may have grown
        return status;
    }
    usr::Vec<uint16_t> units;
    if (!long_name(leaf, len, units)) return abi::kErrInval;
    const uint32_t clus = fs.alloc_cluster();
    if (clus == 0) return abi::kErrNoMem;
    uint8_t dot[32]{};
    for (int i = 0; i < 11; ++i) dot[i] = ' ';
    dot[0] = '.';
    dot[11] = kAttrDir;
    wr_le16(dot + 20, static_cast<uint16_t>(clus >> 16));
    wr_le16(dot + 26, static_cast<uint16_t>(clus));
    if (!fs.dir_write_at(clus, 0, dot)) {
        fs.metadata_failed = true;
        fs.free_chain(clus);
        return abi::kErrIo;
    }
    dot[1] = '.';
    if (!fs.dir_write_at(clus, 1, dot)) {
        fs.metadata_failed = true;
        fs.free_chain(clus);
        return abi::kErrIo;
    }
    if (!fs.set_parent(clus, parent_clus)) {
        fs.free_chain(clus);
        return abi::kErrIo;
    }
    if (!fs.dir_add_entry(parent_clus, leaf, len, kAttrDir, clus, 0u, &made)) {
        fs.free_chain(clus);
        return abi::kErrNoMem;
    }
    uint16_t date = 0, time = 0;
    read_rtc_fat_datetime(ring, &date, &time);
    bool ok = fs.update_entry(made, date, time);
    DirEntryLoc dots = made;
    dots.entry_sec = fs.clus_to_sec(clus);
    dots.entry_off = 0;
    ok = fs.update_entry(dots, date, time) && ok;
    dots.entry_off = 32;
    dots.first_clus = parent_clus == fs.root_clus ? 0u : parent_clus;
    ok = fs.update_entry(dots, date, time) && ok;
    return ok ? abi::kErrOk : abi::kErrIo;
}

int32_t unlink_file(Fat32Fs& fs, abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcPathView path(ring, msg);
    DirEntryLoc file{};
    bool is_root = false;
    if (!path.ok() || !fs.resolve_path(path.data(), path.len(), &file, &is_root) || is_root) return abi::kErrNoEnt;
    if (fs.ex.fat && (file.attr & kAttrReadOnly) != 0) return abi::kErrPerm;
    if ((msg.file_offset & abi::kUnlinkDir) != 0 && (file.attr & kAttrDir) == 0) return abi::kErrNotDir;
    if ((file.attr & kAttrDir) != 0 && !fs.is_empty(file)) return abi::kErrNotEmpty;
    if (!fs.ex.fat) {
        if (!fs.dir_mark_deleted(file)) return abi::kErrIo;
    } else if (!fs.ex.check(fs, file) || !fs.ex.remove(fs, file)) return abi::kErrIo;
    return forget_file(fs, file) ? abi::kErrOk : abi::kErrIo;
}

// Whether the way to a path leads through a directory.
bool is_below(Fat32Fs& fs, const char* path, size_t len, const DirEntryLoc& dir) {
    while (len > 0 && path[len - 1] == '/') --len;
    for (size_t i = 1; i < len; ++i) {
        DirEntryLoc at{};
        bool is_root = false;
        if (path[i] != '/') continue;
        if (!fs.resolve_path(path, i, &at, &is_root)) return false;
        if (!is_root && at.entry_sec == dir.entry_sec && at.entry_off == dir.entry_off) return true;
    }
    return false;
}

int32_t rename_file(Fat32Fs& fs, abi::IoRing& ring, const abi::IpcMsg& msg) {
    const usr::IpcRenamePaths paths(ring, msg);
    if (!paths.ok()) return abi::kErrInval;
    DirEntryLoc src{}, dir{}, old{}, to{};
    bool is_root = false;
    uint32_t dir_clus = 0;
    const char* leaf = nullptr;
    size_t len = 0;
    if (!fs.resolve_path(paths.src(), paths.slen(), &src, &is_root) || is_root ||
        !fs.resolve_parent(paths.dst(), paths.dlen(), &dir_clus, &leaf, &len, &dir) || is_dot_or_dotdot(leaf, len)) return abi::kErrNoEnt;
    const bool is_dir = (src.attr & kAttrDir) != 0;
    if (is_dir && is_below(fs, paths.dst(), paths.dlen(), src)) return abi::kErrInval;
    // Names that differ in case only are the same file.
    const bool exists = fs.resolve_path(paths.dst(), paths.dlen(), &old, &is_root);
    const bool replaces = exists && (old.entry_sec != src.entry_sec || old.entry_off != src.entry_off);
    if (replaces && ((old.attr & kAttrDir) != 0) != is_dir) return abi::kErrInval;
    if (replaces && is_dir && !fs.is_empty(old)) return abi::kErrNotEmpty;
    if (fs.ex.fat) {
        if (replaces && (old.attr & kAttrReadOnly) != 0) return abi::kErrPerm;
        if (replaces && !fs.ex.check(fs, old)) return abi::kErrIo;
        to = src;
        const int32_t status = fs.ex.rename(fs, src, dir, leaf, len, exists ? &old : nullptr, to, exfat_stamp(ring));
        find_open(dir, &dir); // it may have grown
        if (status != abi::kErrOk) return status;
        const bool freed = !replaces || forget_file(fs, old); // before src gets its place
        find_open(src, &to);
        return freed ? abi::kErrOk : abi::kErrIo;
    }
    usr::Vec<uint16_t> units;
    if (!long_name(leaf, len, units)) return abi::kErrInval;
    uint8_t was[32];
    const uint8_t* const entry = fs.sec_get(src.entry_sec);
    if (!entry) return abi::kErrIo;
    __builtin_memcpy(was, entry + src.entry_off, 32);
    if (replaces && (!fs.dir_mark_deleted(old) || !forget_file(fs, old))) return abi::kErrIo;
    if (!fs.dir_add_entry(dir_clus, leaf, len, src.attr, src.first_clus, src.size, &to)) {
        if (dir_clus != src.dir_clus || !fs.dir_rename_in_place(src, leaf, len, &to)) return abi::kErrNoMem;
    } else if (!fs.dir_mark_deleted(src)) return abi::kErrIo;
    if (!fs.keep_times(was, to)) return abi::kErrIo;
    if (is_dir && !fs.set_parent(src.first_clus, dir_clus)) return abi::kErrIo;
    find_open(src, &to);
    return fs.metadata_failed ? static_cast<int32_t>(abi::kErrIo) : static_cast<int32_t>(abi::kErrOk);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t task_id) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    static Fat32Fs fs{};
    fs.ring = &ring;

    // Serves nothing but the volume that mount names.
    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/fat";
    char dev_path[usr::kDevicePath]{};
    const int32_t dev = args.open(ring, &dev_path);
    if (dev < 0 || !fs.init_buffers() || !fs.link.init(ring, dev_path, args.open_flags(), dev) || !fs.probe_and_mount(dev) || (fs.ex.fat && args.rw && !fs.ex.prepare(fs))) usr::exit(ring, 1);
    fs.blk_fd = dev;

    // op_flags=3: prefix mount + batched linked IPC chains
    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)), abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFsSpace | (args.rw ? 0u : abi::kServeReadOnly), 103);
    usr::set_serve_fstype(serve, fs.ex.fat ? "exfat" : "vfat");
    if (usr::ring_call(ring, serve) < 0) usr::exit(ring, 1);

    usr::PmHook pm;
    {
        char pm_name[24]{};
        size_t pn = usr::append_str(pm_name, 0, "05-fat-");
        pn = usr::append_uint(pm_name, pn, static_cast<uint64_t>(task_id));
        pm_name[pn] = '\0';
        (void)pm.init(ring, pm_name);
    }

    abi::IpcMsg msg;
    for (bool ending = false;;) {
        const int32_t r = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kIpcRecv,
                                                             abi::kIpcRecvAny,
                                                             reinterpret_cast<uintptr_t>(&msg),
                                                             sizeof(msg), 0, 104));
        if (r <= 0) continue;
        if (pm.handle(
                ring, msg,
                [&]() -> int32_t {
                    if (args.rw) (void)fs.fsync_all();
                    return abi::kErrOk;
                },
                [&]() -> int32_t { return abi::kErrOk; })) {
            continue;
        }

        int32_t reply_status = abi::kErrOk;
        usr::StatReply stat;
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
        if (changes && fs.metadata_failed) {
            reply_status = abi::kErrIo;
        } else if (changes && (!args.rw || !usr::may_request(ring, msg))) {
            reply_status = abi::kErrPerm;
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
            } else if (usr::str_eq(rel, rlen, ".ctl")) {
                reply_status = static_cast<int32_t>(kCtlFid);
            } else {
                DirEntryLoc loc{};
                bool is_root = false;
                bool found = fs.resolve_path(rel, rlen, &loc, &is_root);
                const bool exists = found && abi::must_create(msg.file_offset);
                int32_t missing = abi::kErrNoEnt;
                if (!found && (msg.file_offset & abi::kOpenCreate) != 0) {
                    uint32_t pclus = 0;
                    const char* leaf = nullptr;
                    size_t llen = 0;
                    DirEntryLoc parent{};
                    if (fs.resolve_parent(rel, rlen, &pclus, &leaf, &llen, &parent) && !is_dot_or_dotdot(leaf, llen)) {
                        if (fs.ex.fat) {
                            missing = fs.ex.create(fs, parent, leaf, llen, loc, exfat_stamp(ring));
                            find_open(parent, &parent); // it may have grown
                        } else if (usr::Vec<uint16_t> units; !long_name(leaf, llen, units)) missing = abi::kErrInval;
                        else missing = fs.dir_add_entry(pclus, leaf, llen, kAttrArchive, 0u, 0u, &loc) ? abi::kErrOk : abi::kErrNoMem;
                        found = missing == abi::kErrOk;
                    }
                }
                if (!found) {
                    reply_status = missing;
                } else if (exists) {
                    reply_status = abi::kErrExists;
                } else if ((msg.file_offset & (abi::kOpenWrite | abi::kOpenTrunc)) != 0 &&
                           (is_root || (loc.attr & kAttrDir) != 0)) {
                    reply_status = abi::kErrInval;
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
                            const bool freed = fs.resize(loc, 0);
                            if (!store_entry(fs, ring, loc) || !freed) {
                                reply_status = abi::kErrIo;
                                goto send_reply;
                            }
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
                        g_fids[slot].last_clus_idx = 0;
                        g_fids[slot].last_clus = 0;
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
                    if (f.is_root || (f.loc.attr & kAttrDir) != 0) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            const uint32_t dclus = !f.is_root && f.loc.first_clus >= 2u ? f.loc.first_clus : fs.root_clus;
                            return (fs.ex.fat ? fs.list_exfat(f.loc, out) : fs.list_dir(dclus, out)) ? abi::kErrOk : abi::kErrIo;
                        });
                    } else if (fs.ex.fat) {
                        const int32_t n = fs.ex.read(fs, f.loc, msg.file_offset, dst + msg.shm_offset, msg.len);
                        reply_status = n < 0 ? static_cast<int32_t>(abi::kErrIo) : n;
                    } else {
                        const uint32_t foff = msg.file_offset < UINT32_MAX ? msg.file_offset : UINT32_MAX;
                        size_t to_read = (foff < f.loc.size) ? (f.loc.size - foff) : 0u;
                        if (to_read > msg.len) to_read = msg.len;
                        size_t copied = 0;
                        const uint32_t want_clus = foff / fs.clus_size;
                        uint32_t cur_clus = f.loc.first_clus;
                        uint32_t clus_idx = 0;
                        if (f.last_clus >= 2u && f.last_clus < fs.max_clus && want_clus >= f.last_clus_idx) {
                            cur_clus = f.last_clus;
                            clus_idx = f.last_clus_idx;
                        }
                        uint32_t in_clus = foff % fs.clus_size;
                        while (clus_idx < want_clus && cur_clus >= 2u && cur_clus < fs.max_clus) {
                            cur_clus = fs.fat_get(cur_clus);
                            ++clus_idx;
                        }
                        bool io_err = false;
                        while (copied < to_read && cur_clus >= 2u && cur_clus < fs.max_clus) {
                            const uint32_t sec_idx = in_clus / 512u;
                            const uint32_t sec_off = in_clus % 512u;
                            const uint32_t sec = fs.clus_to_sec(cur_clus) + sec_idx;
                            const uint32_t left = static_cast<uint32_t>(to_read - copied);
                            char* out = dst + msg.shm_offset + copied;
                            uint32_t chunk;
                            if (!sec_off && left >= 1024u) {
                                const uint32_t first = cur_clus;
                                const uint32_t limit = left < Fat32Fs::kBulk ? left & ~511u : Fat32Fs::kBulk;
                                chunk = read_run(cur_clus, in_clus, fs.clus_size, limit, [&](uint32_t c) {
                                    return c + 1 < fs.max_clus ? fs.fat_get(c) : kEoc;
                                });
                                if (!fs.transfer(false, sec, out, nullptr, chunk)) { io_err = true; break; }
                                clus_idx += cur_clus - first;
                                in_clus = in_clus + chunk - (cur_clus - first) * fs.clus_size;
                            } else {
                                chunk = 512u - sec_off;
                                if (chunk > left) chunk = left;
                                const uint8_t* sp = fs.sec_get(sec);
                                if (!sp) { io_err = true; break; }
                                __builtin_memcpy(out, sp + sec_off, chunk);
                                in_clus += chunk;
                            }
                            copied += chunk;
                            if (in_clus >= fs.clus_size) {
                                in_clus = 0;
                                cur_clus = fs.fat_get(cur_clus);
                                ++clus_idx;
                            }
                        }
                        if (!io_err && cur_clus >= 2u && cur_clus < fs.max_clus) {
                            f.last_clus_idx = clus_idx;
                            f.last_clus = cur_clus;
                        }
                        if (io_err) {
                            reply_status = abi::kErrIo;
                        } else {
                            if (dst && copied < msg.len) dst[msg.shm_offset + copied] = '\0';
                            reply_status = static_cast<int32_t>(copied);
                        }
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
                if (usr::starts_with(src, clen, "sync")) {
                    if (!abi::client_root(msg)) reply_status = abi::kErrPerm;
                    else reply_status = fs.fsync_all() && !fs.ex.failed ? static_cast<int32_t>(clen) : abi::kErrIo;
                } else if (usr::str_eq(src, clen, "unmount")) {
                    bool in_use = false;
                    for (size_t i = 0; i < g_fids.size(); ++i) in_use |= g_fids[i].used;
                    // (after a failed update no later sync succeeds, and only a new mount helps)
                    ending = abi::client_root(msg) && !in_use &&
                             ((fs.fsync_all() && (!fs.ex.dirty || fs.ex.mark(fs, false))) || fs.metadata_failed);
                    reply_status = ending ? static_cast<int32_t>(clen) : !abi::client_root(msg) ? abi::kErrPerm : in_use ? abi::kErrBusy : abi::kErrIo;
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
                if (msg.file_offset > UINT32_MAX) {
                    reply_status = abi::kErrTooBig;
                    goto send_reply;
                }
                const uint32_t foff = (msg.reserved & abi::kIpcFlagAppend) ? f.loc.size : msg.file_offset;
                if (wlen > UINT32_MAX - foff) wlen = UINT32_MAX - foff; // the largest file
                const bool zero = foff < f.loc.size || foff % fs.clus_size != 0u || wlen < fs.clus_size;
                uint32_t cur_clus = 0;
                if (wlen > 0 && ((foff > f.loc.size && !fs.resize(f.loc, foff)) ||
                                 (cur_clus = fs.cluster_at(f.loc, foff, true, zero)) == 0u)) {
                    reply_status = !store_entry(fs, ring, f.loc) ? abi::kErrIo : abi::kErrNoMem;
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
                        uint32_t slot = 0;
                        uint8_t* sp = fs.sec_get(sec, &slot);
                        if (!sp) { reply_status = abi::kErrIo; break; }
                        __builtin_memcpy(sp + sec_off, src + written, chunk);
                        fs.cache.mark_dirty(slot);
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
                if (!store_entry(fs, ring, f.loc)) reply_status = abi::kErrIo;
                else {
                    if (written > 0) reply_status = abi::kErrOk;
                    if (reply_status == abi::kErrOk) reply_status = static_cast<int32_t>(written);
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFtruncate)) {
            if (!g_fids.open(msg.fid) || !g_fids[msg.fid - 1u].writable) {
                reply_status = abi::kErrBadFd;
            } else if (OpenFid& f = g_fids[msg.fid - 1u]; f.is_root || (f.loc.attr & kAttrDir) != 0) {
                reply_status = abi::kErrInval;
            } else if (fs.ex.fat) {
                if (fs.ex.resize(fs, f.loc, msg.file_offset, exfat_stamp(ring))) find_open(f.loc, &f.loc);
                else reply_status = abi::kErrIo;
            } else if (msg.file_offset > UINT32_MAX) {
                reply_status = abi::kErrTooBig;
            } else {
                const uint32_t before = f.loc.size;
                if (!fs.resize(f.loc, static_cast<uint32_t>(msg.file_offset))) {
                    reply_status = fs.metadata_failed ? abi::kErrIo : abi::kErrNoMem;
                    if (!fs.metadata_failed) fs.resize(f.loc, before);
                }
                if (!store_entry(fs, ring, f.loc)) reply_status = abi::kErrIo;
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            if (!close_file(fs, fid) || fs.metadata_failed) reply_status = abi::kErrIo;
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir)) {
            reply_status = make_directory(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kUnlink)) {
            reply_status = unlink_file(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRename)) {
            reply_status = rename_file(fs, ring, msg);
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
                reply_status = stat.status(kind, size);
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

        abi::Sqe reply = usr::make_sqe(abi::OpCode::kIpcReply, msg.req_id, 0, 0, static_cast<uint32_t>(reply_status), 105);
        stat.put(reply);
        usr::ring_call(ring, reply);
        if (ending) usr::exit(ring, 0);
    }
}
