// UDF (ECMA-167 / ISO 13346) read-only filesystem server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fs_space.h"
#include "common/blk_link.h"
#include "common/mount_args.h"
#include "common/open_files.h"
#include "common/path_walk.h"
#include "common/ring_client.h"
#include "abi/calendar.h"
#include "abi/endian.h"
#include "abi/utf8.h"
#include "usr/usr.h"

namespace {

using abi::rd_le16;
using abi::rd_le32;
using abi::rd_le64;

constexpr uint16_t kTagSpar = 0u;   // Sparing Table
constexpr uint16_t kTagAvdp = 2u;   // Anchor Volume Descriptor Pointer
constexpr uint16_t kTagPd   = 5u;   // Partition Descriptor
constexpr uint16_t kTagLvd  = 6u;   // Logical Volume Descriptor
constexpr uint16_t kTagTd   = 8u;   // Terminating Descriptor
constexpr uint16_t kTagFsd  = 256u; // File Set Descriptor
constexpr uint16_t kTagFid  = 257u; // File Identifier Descriptor
constexpr uint16_t kTagAed  = 258u; // Allocation Extent Descriptor
constexpr uint16_t kTagFe   = 261u; // File Entry
constexpr uint16_t kTagEfe  = 266u; // Extended File Entry

constexpr uint8_t kFileTypeUnspec     = 0u;
constexpr uint8_t kFileTypeDir        = 4u;
constexpr uint8_t kFileTypeFile       = 5u;
constexpr uint8_t kFileTypeSymlink    = 12u;
constexpr uint8_t kFileTypeVat        = 248u;
constexpr uint8_t kFileTypeMetaFile   = 250u;
constexpr uint8_t kFileTypeMetaMirror = 251u;

constexpr uint8_t kFidDeleted = 0x04u;
constexpr uint8_t kFidParent  = 0x08u;

constexpr uint32_t kAdShort  = 0u;
constexpr uint32_t kAdLong   = 1u;
constexpr uint32_t kAdInline = 3u;

constexpr uint32_t kInvalidLoc = 0xFFFFFFFFu;
constexpr uint32_t kSparingDefective = 0xFFFFFFF0u;

enum class PartMapType : uint8_t {
    kNone = 0,
    kPhys = 1,
    kSparable = 2,
    kMeta = 3,
    kVat = 4,
};

// Trivially destructible dynamic buffer (safe in static objects with -fno-c++-static-destructors).
template <typename T>
struct PodBuf {
    T*     data;
    size_t count;
    size_t cap;

    void reset() {
        if (data) usr::free(data);
        data = nullptr;
        count = 0;
        cap = 0;
    }

    bool reserve(size_t n) {
        if (n <= cap) return true;
        size_t next = cap ? cap : 16u;
        while (next < n) next *= 2u;
        T* p = static_cast<T*>(usr::malloc(next * sizeof(T)));
        if (!p) return false;
        for (size_t i = 0; i < count; ++i) p[i] = data[i];
        if (data) usr::free(data);
        data = p;
        cap = next;
        return true;
    }

    bool push(const T& v) {
        if (count == cap && !reserve(count + 1u)) return false;
        data[count++] = v;
        return true;
    }
};

struct PhysPart {
    uint16_t part_num;
    uint32_t start; // in logical sectors
    uint32_t len;   // in logical blocks
};

struct SparingEntry {
    uint32_t orig_loc;   // partition-relative LBN (packet-aligned)
    uint32_t mapped_loc; // absolute logical sector number
};

struct MetaExtent {
    uint32_t meta_lbn;
    uint32_t phys_lbn;
    uint32_t blocks;
    uint16_t part_ref;
    bool     sparse;
};

struct PartMap {
    PartMapType type;
    uint16_t    part_num;
    uint16_t    phys_idx;
    uint16_t    base_part_ref; // underlying Type 1 / Sparable part_ref (0xFFFF if none)
    // Sparable Partition fields
    uint16_t    packet_len;
    uint8_t     num_sparing_tables;
    uint32_t    sparing_table_size;
    uint32_t    sparing_table_locs[4];
    // Metadata Partition fields
    uint32_t    meta_file_loc;
    uint32_t    meta_mirror_loc;
};

bool regid_eq(const uint8_t* regid, const char* id) {
    const uint8_t* p = regid + 1u; // skip flags byte
    size_t i = 0;
    for (; id[i] != '\0'; ++i) {
        if (i >= 23u || p[i] != static_cast<uint8_t>(id[i])) return false;
    }
    return i == 23u || p[i] == 0u;
}

using usr::map_client_shm;

bool name_eq(const char* a, size_t alen, const char* b, size_t blen) {
    return usr::str_eq(a, alen, b, blen);
}

bool valid_tag(const uint8_t* p, uint16_t expected_id) {
    if (rd_le16(p) != expected_id) return false;
    uint32_t sum = 0;
    for (size_t i = 0; i < 16u; ++i) {
        if (i != 4u) sum += p[i];
    }
    return (sum & 0xFFu) == p[4];
}

constexpr size_t kNameBytes = 3u * 255u + utf8::kMostBytes + 1u; // an identifier of 255 bytes in UTF-8

// Decode OSTA Compressed Unicode (CS0: comp_id 8 or 16) into UTF-8.
size_t decode_cs0(const uint8_t* src, size_t slen, char* out, size_t cap) {
    size_t pos = 0;
    if (slen == 0 || cap == 0) return 0;
    const uint32_t bytes = src[0] == 8u ? 1u : src[0] == 16u ? 2u : 0u; // of a unit
    if (bytes != 0) utf8::from_utf16((slen - 1u) / bytes, [&](size_t i) {
        return bytes == 1u ? uint32_t{src[1u + i]} : uint32_t{abi::rd_be16(src + 1u + i * 2u)};
    }, [&](uint32_t c) {
        if (pos + utf8::kMostBytes < cap) pos += utf8::encode(c, out + pos);
    });
    out[pos] = '\0';
    return pos;
}

// ECMA-167 timestamp: local time with the offset to UTC in minutes
uint32_t read_time(const uint8_t* p) {
    const uint16_t zone = rd_le16(p);
    const uint32_t minutes = zone & 0x7FFu;
    const bool west = (zone & 0x800u) != 0;
    const uint64_t local = abi::civil_to_unix(rd_le16(p + 2), p[4], p[5], p[6], p[7], p[8]);
    if (zone >> 12 != 1u || (zone & 0xFFFu) == 0x801u) return static_cast<uint32_t>(local); // no offset is stored
    return static_cast<uint32_t>(west ? local + (0x800u - minutes) * 60u : local - minutes * 60u);
}

struct UdfEntry {
    uint32_t icb_lbn;
    uint16_t icb_part_ref;
    uint64_t info_len;
    uint32_t unique_id;
    uint8_t  file_type; // 4=dir, 5=file, 12=symlink (plus 0/248/250/251 internally)
    uint8_t  ad_type;   // icb_flags & 7
    uint32_t ad_off;
    uint32_t ad_len;
    usr::Owner owner{};
    uint16_t links = 1;
    uint32_t atime = 0, mtime = 0, ctime = 0;

    bool is_dir() const { return file_type == kFileTypeDir; }
    bool is_symlink() const { return file_type == kFileTypeSymlink; }
};

struct UdfFs {
    abi::IoRing* ring;
    int32_t  blk_fd;
    usr::BlkLink link;
    uint32_t shm_id;
    char*    shm_buf;

    uint32_t sector_size;
    uint32_t block_size;
    uint32_t part_start; // primary partition start in logical sectors
    uint32_t part_len;   // primary partition length in logical blocks
    uint32_t fsd_lbn;
    uint16_t fsd_part_ref;
    UdfEntry root_entry;
    bool     mounted;

    static constexpr size_t kMaxPhysParts = 8;
    static constexpr size_t kMaxPartMaps  = 8;
    PhysPart phys_parts[kMaxPhysParts];
    uint32_t num_phys_parts;
    PartMap  part_maps[kMaxPartMaps];
    uint32_t num_part_maps;

    PodBuf<SparingEntry> sparing_entries;
    PodBuf<MetaExtent>   meta_extents;
    PodBuf<uint32_t>     vat_entries;
    PartMapType          active_map_type;

    // 8-slot 4096-byte block cache + 64 KiB bulk read window inside one SHM object.
    static constexpr size_t   kCacheSlots = 8;
    static constexpr uint32_t kSlotSize   = 4096u;
    static constexpr uint32_t kBulkOff    = static_cast<uint32_t>(kCacheSlots) * kSlotSize;
    static constexpr uint32_t kBulkBytes  = 65536u;
    static constexpr uint32_t kShmBytes   = kBulkOff + kBulkBytes;
    uint64_t cache_off[kCacheSlots];
    uint32_t cache_len[kCacheSlots];
    uint32_t cache_age[kCacheSlots];
    bool     cache_valid[kCacheSlots];
    uint32_t cache_clock;

    void invalidate_cache() {
        for (size_t i = 0; i < kCacheSlots; ++i) cache_valid[i] = false;
    }

    void reset_maps() {
        num_phys_parts = 0;
        num_part_maps = 0;
        sparing_entries.reset();
        meta_extents.reset();
        vat_entries.reset();
        active_map_type = PartMapType::kPhys;
        part_start = 0;
        part_len = 0;
        fsd_lbn = 0;
        fsd_part_ref = 0;
    }

    const char* active_map_name() const {
        switch (active_map_type) {
            case PartMapType::kMeta:     return "meta";
            case PartMapType::kVat:      return "vat";
            case PartMapType::kSparable: return "sparable";
            default:                     return "phys";
        }
    }

    const uint8_t* read_bytes_cached(uint64_t byte_off, uint32_t len) {
        if (!shm_buf || len == 0 || len > kSlotSize) return nullptr;
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (cache_valid[i] && cache_off[i] == byte_off && cache_len[i] == len) {
                cache_age[i] = ++cache_clock;
                return reinterpret_cast<const uint8_t*>(shm_buf) + i * kSlotSize;
            }
        }
        size_t victim = 0;
        uint32_t oldest = 0xFFFFFFFFu;
        for (size_t i = 0; i < kCacheSlots; ++i) {
            if (!cache_valid[i]) { victim = i; break; }
            if (cache_age[i] < oldest) { oldest = cache_age[i]; victim = i; }
        }
        abi::Sqe sq = usr::make_sqe(abi::OpCode::kRead, static_cast<uint32_t>(blk_fd),
                                    0, len, 0, 300);
        sq.flags = abi::kSqeFlagShm;
        sq.aux[0] = shm_id;
        sq.offset = static_cast<uint32_t>(victim) * kSlotSize;
        sq.aux[1] = byte_off;
        const int32_t r = link.io(sq, nullptr);
        if (r < static_cast<int32_t>(len)) return nullptr;
        cache_valid[victim] = true;
        cache_off[victim] = byte_off;
        cache_len[victim] = len;
        cache_age[victim] = ++cache_clock;
        return reinterpret_cast<const uint8_t*>(shm_buf) + victim * kSlotSize;
    }

    const uint8_t* read_sector(uint64_t sec) {
        return read_bytes_cached(sec * sector_size, sector_size);
    }

    const uint8_t* read_phys_block(uint32_t phys_idx, uint32_t lbn) {
        if (phys_idx >= num_phys_parts) return nullptr;
        const uint64_t base = static_cast<uint64_t>(phys_parts[phys_idx].start) * sector_size;
        return read_bytes_cached(base + static_cast<uint64_t>(lbn) * block_size, block_size);
    }

    const uint8_t* read_block(uint16_t part_ref, uint32_t lbn, uint32_t depth = 0) {
        if (depth >= 4u || part_ref >= num_part_maps) return nullptr;
        const PartMap& pm = part_maps[part_ref];
        if (pm.type == PartMapType::kPhys) {
            return read_phys_block(pm.phys_idx, lbn);
        }
        if (pm.type == PartMapType::kSparable) {
            if (pm.packet_len > 0 && sparing_entries.count > 0) {
                const uint32_t pkt_lbn = (lbn / pm.packet_len) * pm.packet_len;
                const uint32_t pkt_off = lbn % pm.packet_len;
                for (size_t i = 0; i < sparing_entries.count; ++i) {
                    if (sparing_entries.data[i].orig_loc == pkt_lbn) {
                        const uint64_t byte_off =
                            static_cast<uint64_t>(sparing_entries.data[i].mapped_loc) * sector_size +
                            static_cast<uint64_t>(pkt_off) * block_size;
                        return read_bytes_cached(byte_off, block_size);
                    }
                }
            }
            return read_phys_block(pm.phys_idx, lbn);
        }
        if (pm.type == PartMapType::kMeta) {
            // Binary search sorted metadata extents.
            size_t lo = 0, hi = meta_extents.count;
            while (lo < hi) {
                const size_t mid = lo + ((hi - lo) >> 1);
                const MetaExtent& e = meta_extents.data[mid];
                if (lbn < e.meta_lbn) {
                    hi = mid;
                } else if (lbn >= e.meta_lbn + e.blocks) {
                    lo = mid + 1u;
                } else {
                    if (e.sparse) {
                        static const uint8_t kZeroBlock[kSlotSize]{};
                        return kZeroBlock;
                    }
                    const uint32_t target_lbn = e.phys_lbn + (lbn - e.meta_lbn);
                    if (e.part_ref < num_part_maps && e.part_ref != part_ref) {
                        return read_block(e.part_ref, target_lbn, depth + 1u);
                    }
                    return read_phys_block(pm.phys_idx, target_lbn);
                }
            }
            return nullptr;
        }
        if (pm.type == PartMapType::kVat) {
            if (lbn >= vat_entries.count) return nullptr;
            const uint32_t phys_lbn = vat_entries.data[lbn];
            if (phys_lbn == kInvalidLoc) return nullptr;
            if (pm.base_part_ref < num_part_maps && pm.base_part_ref != part_ref) {
                return read_block(pm.base_part_ref, phys_lbn, depth + 1u);
            }
            return read_phys_block(pm.phys_idx, phys_lbn);
        }
        return nullptr;
    }

    bool parse_icb_buf(const uint8_t* blk, uint32_t buf_len, uint32_t lbn, uint16_t part_ref,
                       UdfEntry* out, bool allow_special = false) const {
        if (!blk || buf_len < 176u) return false;
        const uint16_t tag_id = rd_le16(blk);
        uint32_t ea_off = 0;
        uint32_t hdr_size = 0;
        uint32_t uid_off = 0;
        if (tag_id == kTagFe && valid_tag(blk, kTagFe)) {
            uid_off = 160u;
            ea_off = 168u;
            hdr_size = 176u;
        } else if (tag_id == kTagEfe && valid_tag(blk, kTagEfe)) {
            uid_off = 200u;
            ea_off = 208u;
            hdr_size = 216u;
        } else {
            return false;
        }
        if (hdr_size > buf_len) return false;
        const uint8_t ftype = blk[27];
        if (!allow_special) {
            if (ftype != kFileTypeDir && ftype != kFileTypeFile && ftype != kFileTypeSymlink) {
                return false;
            }
        }
        const uint16_t icb_flags = rd_le16(blk + 34);
        const uint32_t l_ea = rd_le32(blk + ea_off);
        const uint32_t l_ad = rd_le32(blk + ea_off + 4u);
        const uint64_t ad_off = static_cast<uint64_t>(hdr_size) + l_ea;
        if (ad_off > buf_len) return false;
        uint32_t clamped_ad = l_ad;
        if (ad_off + clamped_ad > buf_len) {
            clamped_ad = static_cast<uint32_t>(buf_len - ad_off);
        }
        out->icb_lbn      = lbn;
        out->icb_part_ref = part_ref;
        out->info_len     = rd_le64(blk + 56);
        out->unique_id    = static_cast<uint32_t>(rd_le64(blk + uid_off));
        out->file_type    = ftype;
        // Five permission bits each for others, group and owner, the low three as in a Unix mode
        const uint32_t perm = rd_le32(blk + 44);
        out->owner.mode   = static_cast<uint16_t>((perm & 7u) | (perm >> 5 & 7u) << 3 | (perm >> 10 & 7u) << 6 |
                                                  ((icb_flags & 0x100u) << 1) | ((icb_flags & 0x80u) << 3) | ((icb_flags & 0x40u) << 5));
        out->owner.uid    = rd_le32(blk + 36);
        out->owner.gid    = rd_le32(blk + 40);
        const uint32_t times = tag_id == kTagFe ? 72u : 80u;
        out->links        = rd_le16(blk + 48);
        out->atime        = read_time(blk + times);
        out->mtime        = read_time(blk + times + 12u);
        out->ctime        = read_time(blk + (tag_id == kTagFe ? 96u : 116u));
        out->ad_type      = static_cast<uint8_t>(icb_flags & 7u);
        out->ad_off       = static_cast<uint32_t>(ad_off);
        out->ad_len       = clamped_ad;
        return true;
    }

    bool parse_icb(uint32_t lbn, uint16_t part_ref, UdfEntry* out, bool allow_special = false) {
        const uint8_t* blk = read_block(part_ref, lbn);
        return parse_icb_buf(blk, block_size, lbn, part_ref, out, allow_special);
    }

    bool load_sparing_table(const PartMap& pm) {
        sparing_entries.reset();
        const uint8_t ntables = pm.num_sparing_tables <= 4u ? pm.num_sparing_tables : 4u;
        uint32_t best_seq = 0;
        bool have_best = false;
        uint32_t best_loc = 0;
        uint16_t best_rt_l = 0;

        for (uint8_t i = 0; i < ntables; ++i) {
            const uint32_t loc = pm.sparing_table_locs[i];
            if (loc == 0 || loc == kInvalidLoc) continue;
            const uint8_t* s = read_sector(loc);
            if (!s || sector_size < 56u) continue;
            if (!valid_tag(s, kTagSpar)) continue;
            if (!regid_eq(s + 16u, "*UDF Sparing Table")) continue;
            const uint16_t rt_l = rd_le16(s + 48u);
            const uint32_t seq = rd_le32(s + 52u);
            if (!have_best || seq > best_seq) {
                have_best = true;
                best_seq = seq;
                best_loc = loc;
                best_rt_l = rt_l;
            }
        }
        if (!have_best) return false;

        uint32_t tbl_bytes = 56u + static_cast<uint32_t>(best_rt_l) * 8u;
        if (pm.sparing_table_size >= 56u && pm.sparing_table_size < tbl_bytes) {
            tbl_bytes = pm.sparing_table_size;
        }
        constexpr uint32_t kMaxSparingBytes = 65536u;
        if (tbl_bytes > kMaxSparingBytes) tbl_bytes = kMaxSparingBytes;
        const uint32_t nentries = (tbl_bytes > 56u) ? ((tbl_bytes - 56u) / 8u) : 0u;

        for (uint32_t e = 0; e < nentries; ++e) {
            const uint32_t byte_in_tbl = 56u + e * 8u;
            const uint32_t sec_idx = byte_in_tbl / sector_size;
            const uint32_t sec_off = byte_in_tbl % sector_size;
            uint8_t raw[8];
            if (sec_off + 8u <= sector_size) {
                const uint8_t* s = read_sector(static_cast<uint64_t>(best_loc) + sec_idx);
                if (!s) break;
                for (size_t k = 0; k < 8u; ++k) raw[k] = s[sec_off + k];
            } else {
                const uint8_t* s0 = read_sector(static_cast<uint64_t>(best_loc) + sec_idx);
                const uint8_t* s1 = read_sector(static_cast<uint64_t>(best_loc) + sec_idx + 1u);
                if (!s0 || !s1) break;
                const uint32_t first = sector_size - sec_off;
                for (uint32_t k = 0; k < first; ++k) raw[k] = s0[sec_off + k];
                for (uint32_t k = first; k < 8u; ++k) raw[k] = s1[k - first];
            }
            const uint32_t orig_loc = rd_le32(raw);
            const uint32_t mapped_loc = rd_le32(raw + 4u);
            if (orig_loc < kSparingDefective && mapped_loc != kInvalidLoc) {
                if (!sparing_entries.push(SparingEntry{orig_loc, mapped_loc})) break;
            }
        }
        return true;
    }

    bool load_meta_file_extents(uint32_t meta_lbn, uint16_t base_part_ref, uint32_t phys_idx) {
        meta_extents.reset();
        const uint8_t* fe = (base_part_ref < num_part_maps)
                          ? read_block(base_part_ref, meta_lbn)
                          : read_phys_block(phys_idx, meta_lbn);
        if (!fe) return false;
        static uint8_t fe_buf[kSlotSize];
        for (uint32_t i = 0; i < block_size; ++i) fe_buf[i] = fe[i];

        UdfEntry ent{};
        if (!parse_icb_buf(fe_buf, block_size, meta_lbn, base_part_ref, &ent, true)) return false;
        if (ent.file_type != kFileTypeMetaFile && ent.file_type != kFileTypeMetaMirror) {
            return false;
        }
        const uint32_t ad_size = (ent.ad_type == kAdShort) ? 8u
                               : (ent.ad_type == kAdLong)  ? 16u : 0u;
        if (ad_size == 0) return false;

        const uint8_t* ad_ptr = fe_buf + ent.ad_off;
        uint32_t ad_rem = ent.ad_len;
        uint32_t cur_meta_lbn = 0;
        uint16_t cur_part_ref = base_part_ref;
        uint32_t aed_hops = 0;

        while (ad_rem >= ad_size) {
            const uint32_t raw_len = rd_le32(ad_ptr);
            const uint32_t ext_type = raw_len >> 30;
            const uint32_t ext_len = raw_len & 0x3FFFFFFFu;
            const uint32_t ext_lbn = rd_le32(ad_ptr + 4u);
            const uint16_t ext_part = (ent.ad_type == kAdLong) ? rd_le16(ad_ptr + 8u) : cur_part_ref;
            ad_ptr += ad_size;
            ad_rem -= ad_size;

            if (ext_len == 0) break;

            if (ext_type == 3u) {
                if (++aed_hops > 64u) break;
                const uint8_t* aed = (ext_part < num_part_maps)
                                   ? read_block(ext_part, ext_lbn)
                                   : read_phys_block(phys_idx, ext_lbn);
                if (!aed || !valid_tag(aed, kTagAed)) break;
                for (uint32_t i = 0; i < block_size; ++i) fe_buf[i] = aed[i];
                uint32_t next_len = rd_le32(fe_buf + 20u);
                if (block_size <= 24u) break;
                if (next_len > block_size - 24u) next_len = block_size - 24u;
                ad_ptr = fe_buf + 24u;
                ad_rem = next_len;
                cur_part_ref = ext_part;
                continue;
            }

            const uint32_t nblks = (ext_len + block_size - 1u) / block_size;
            if (nblks > 0) {
                if (nblks > UINT32_MAX - cur_meta_lbn) return false;
                if (!meta_extents.push(MetaExtent{cur_meta_lbn, ext_lbn, nblks, ext_part, ext_type != 0u})) {
                    return false;
                }
                cur_meta_lbn += nblks;
            }
        }
        return meta_extents.count > 0;
    }

    uint64_t find_last_readable_sector() {
        uint64_t lo = 256u;
        if (!read_sector(lo)) {
            lo = 0u;
            if (!read_sector(lo)) return 0u;
        }
        uint64_t hi = static_cast<uint64_t>(part_start) + static_cast<uint64_t>(part_len);
        if (hi <= lo) hi = lo + 1u;
        constexpr uint64_t kMaxSector = 1ULL << 32;
        uint64_t step = hi - lo;
        while (hi < kMaxSector && read_sector(hi)) {
            lo = hi;
            if (step < (kMaxSector >> 1)) step <<= 1;
            hi = (lo <= kMaxSector - step) ? (lo + step) : kMaxSector;
        }
        while (lo + 1u < hi) {
            const uint64_t mid = lo + ((hi - lo) >> 1);
            if (read_sector(mid)) {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        return lo;
    }

    bool load_vat(const PartMap& pm) {
        vat_entries.reset();
        const uint64_t last_sec = find_last_readable_sector();
        if (last_sec == 0) return false;

        constexpr uint64_t kMaxProbeBack = 512u;
        const uint64_t min_sec = (last_sec > kMaxProbeBack) ? (last_sec - kMaxProbeBack) : 0u;
        constexpr uint64_t kMaxVatBytes = 4u * 1024u * 1024u;

        static uint8_t vat_fe_buf[kSlotSize];
        for (uint64_t sec = last_sec; ; --sec) {
            const uint8_t* raw = read_sector(sec);
            if (raw) {
                const uint32_t fe_bytes = (sector_size < kSlotSize) ? sector_size : kSlotSize;
                for (uint32_t i = 0; i < fe_bytes; ++i) vat_fe_buf[i] = raw[i];
                UdfEntry vent{};
                if (parse_icb_buf(vat_fe_buf, fe_bytes, 0u, pm.base_part_ref, &vent, true) &&
                    (vent.file_type == kFileTypeUnspec || vent.file_type == kFileTypeVat ||
                     vent.file_type == kFileTypeFile) &&
                    vent.info_len >= 36u && vent.info_len <= kMaxVatBytes) {
                    const size_t vlen = static_cast<size_t>(vent.info_len);
                    uint8_t* vdata = static_cast<uint8_t*>(usr::malloc(vlen));
                    if (vdata) {
                        const size_t got = read_icb_stream(vat_fe_buf, vent, pm.base_part_ref,
                                                           pm.phys_idx, 0, vdata, vlen);
                        bool ok = false;
                        size_t tbl_off = 0;
                        size_t tbl_count = 0;
                        if (got == vlen) {
                            // Check UDF 1.50 VAT trailer at end of file (36 bytes).
                            if (vlen >= 36u && regid_eq(vdata + vlen - 36u, "*UDF Virtual Alloc Tbl")) {
                                tbl_off = 0;
                                tbl_count = (vlen - 36u) / 4u;
                                ok = true;
                            } else if (vlen >= 152u) {
                                // Check UDF 2.00+ VAT header at start of file.
                                const uint16_t hdr_len = rd_le16(vdata);
                                const uint16_t imp_len = rd_le16(vdata + 2u);
                                if (hdr_len >= 152u && hdr_len <= vlen &&
                                    hdr_len == static_cast<uint32_t>(152u) + imp_len) {
                                    tbl_off = hdr_len;
                                    tbl_count = (vlen - hdr_len) / 4u;
                                    ok = true;
                                }
                            }
                        }
                        if (ok && tbl_count > 0 && vat_entries.reserve(tbl_count)) {
                            for (size_t i = 0; i < tbl_count; ++i) {
                                (void)vat_entries.push(rd_le32(vdata + tbl_off + i * 4u));
                            }
                            usr::free(vdata);
                            return true;
                        }
                        usr::free(vdata);
                    }
                }
            }
            if (sec == min_sec || sec == 0) break;
        }
        return false;
    }

    bool init_partition_maps() {
        if (num_phys_parts == 0) return false;
        if (num_part_maps == 0) {
            part_maps[0] = PartMap{};
            part_maps[0].type = PartMapType::kPhys;
            part_maps[0].part_num = phys_parts[0].part_num;
            num_part_maps = 1;
        }

        // Resolve physical partition indices.
        for (uint32_t i = 0; i < num_part_maps; ++i) {
            part_maps[i].phys_idx = 0;
            part_maps[i].base_part_ref = 0xFFFFu;
            for (uint32_t p = 0; p < num_phys_parts; ++p) {
                if (phys_parts[p].part_num == part_maps[i].part_num) {
                    part_maps[i].phys_idx = static_cast<uint16_t>(p);
                    break;
                }
            }
        }

        // Resolve base_part_ref for Metadata and VAT partitions (pointing to matching Phys/Sparable map).
        for (uint32_t i = 0; i < num_part_maps; ++i) {
            if (part_maps[i].type == PartMapType::kMeta || part_maps[i].type == PartMapType::kVat) {
                for (uint32_t j = 0; j < num_part_maps; ++j) {
                    if (j == i) continue;
                    if ((part_maps[j].type == PartMapType::kPhys ||
                         part_maps[j].type == PartMapType::kSparable) &&
                        part_maps[j].part_num == part_maps[i].part_num) {
                        part_maps[i].base_part_ref = static_cast<uint16_t>(j);
                        break;
                    }
                }
            }
        }

        // Set primary part_start / part_len from first physical partition (or fsd partition's phys).
        uint32_t primary_phys = 0;
        if (fsd_part_ref < num_part_maps) primary_phys = part_maps[fsd_part_ref].phys_idx;
        part_start = phys_parts[primary_phys].start;
        part_len   = phys_parts[primary_phys].len;

        // Step 1: Load Sparable partition tables first (Metadata/VAT may sit on top of Sparable).
        for (uint32_t i = 0; i < num_part_maps; ++i) {
            if (part_maps[i].type == PartMapType::kSparable) {
                // Sparing table load is best-effort if all entries are unused, but fail if none valid.
                if (!load_sparing_table(part_maps[i])) return false;
            }
        }

        // Step 2: Load Metadata partition extent list (with mirror fallback).
        for (uint32_t i = 0; i < num_part_maps; ++i) {
            if (part_maps[i].type == PartMapType::kMeta) {
                bool ok = false;
                if (part_maps[i].meta_file_loc != kInvalidLoc) {
                    ok = load_meta_file_extents(part_maps[i].meta_file_loc,
                                                part_maps[i].base_part_ref,
                                                part_maps[i].phys_idx);
                }
                if (!ok && part_maps[i].meta_mirror_loc != kInvalidLoc) {
                    ok = load_meta_file_extents(part_maps[i].meta_mirror_loc,
                                                part_maps[i].base_part_ref,
                                                part_maps[i].phys_idx);
                }
                if (!ok) return false;
            }
        }

        // Step 3: Load VAT for Virtual partition.
        for (uint32_t i = 0; i < num_part_maps; ++i) {
            if (part_maps[i].type == PartMapType::kVat) {
                if (!load_vat(part_maps[i])) return false;
            }
        }

        // Determine active map type for .ctl reporting.
        active_map_type = PartMapType::kPhys;
        if (fsd_part_ref < num_part_maps && part_maps[fsd_part_ref].type != PartMapType::kNone) {
            active_map_type = part_maps[fsd_part_ref].type;
        }
        if (active_map_type == PartMapType::kPhys) {
            for (uint32_t i = 0; i < num_part_maps; ++i) {
                if (part_maps[i].type == PartMapType::kMeta) {
                    active_map_type = PartMapType::kMeta;
                    break;
                }
                if (part_maps[i].type == PartMapType::kVat) {
                    active_map_type = PartMapType::kVat;
                } else if (part_maps[i].type == PartMapType::kSparable &&
                           active_map_type == PartMapType::kPhys) {
                    active_map_type = PartMapType::kSparable;
                }
            }
        }
        return true;
    }

    void parse_lvd_part_maps(uint32_t lvd_sec, uint32_t map_table_len, uint32_t nmaps) {
        num_part_maps = 0;
        if (nmaps == 0 || map_table_len == 0) return;
        if (nmaps > kMaxPartMaps) nmaps = kMaxPartMaps;
        constexpr uint32_t kMaxMapTable = 2048u;
        if (map_table_len > kMaxMapTable) map_table_len = kMaxMapTable;

        uint8_t tbl[kMaxMapTable];
        uint32_t copied = 0;
        while (copied < map_table_len) {
            const uint32_t abs_off = 440u + copied;
            const uint32_t sec_idx = abs_off / sector_size;
            const uint32_t sec_off = abs_off % sector_size;
            const uint8_t* s = read_sector(static_cast<uint64_t>(lvd_sec) + sec_idx);
            if (!s) break;
            uint32_t step = sector_size - sec_off;
            if (step > map_table_len - copied) step = map_table_len - copied;
            for (uint32_t k = 0; k < step; ++k) tbl[copied + k] = s[sec_off + k];
            copied += step;
        }

        uint32_t off = 0;
        for (uint32_t m = 0; m < nmaps && off + 2u <= copied; ++m) {
            const uint8_t mtype = tbl[off];
            const uint8_t mlen = tbl[off + 1u];
            if (mlen < 2u || off + mlen > copied) break;

            PartMap pm{};
            if (mtype == 1u && mlen >= 6u) {
                pm.type = PartMapType::kPhys;
                pm.part_num = rd_le16(tbl + off + 4u);
            } else if (mtype == 2u && mlen >= 64u) {
                const uint8_t* eid = tbl + off + 4u;
                pm.part_num = rd_le16(tbl + off + 38u);
                if (regid_eq(eid, "*UDF Virtual Partition")) {
                    pm.type = PartMapType::kVat;
                } else if (regid_eq(eid, "*UDF Sparable Partition")) {
                    pm.type = PartMapType::kSparable;
                    pm.packet_len = rd_le16(tbl + off + 40u);
                    pm.num_sparing_tables = tbl[off + 42u];
                    pm.sparing_table_size = rd_le32(tbl + off + 44u);
                    for (uint32_t k = 0; k < 4u; ++k) {
                        pm.sparing_table_locs[k] = rd_le32(tbl + off + 48u + k * 4u);
                    }
                } else if (regid_eq(eid, "*UDF Metadata Partition")) {
                    pm.type = PartMapType::kMeta;
                    pm.meta_file_loc = rd_le32(tbl + off + 40u);
                    pm.meta_mirror_loc = rd_le32(tbl + off + 44u);
                } else {
                    pm.type = PartMapType::kNone;
                }
            }
            part_maps[num_part_maps++] = pm;
            off += mlen;
        }
    }

    bool parse_vds(uint32_t vds_loc, uint32_t vds_len) {
        if (vds_len < sector_size) return false;
        reset_maps();
        uint32_t nsec = vds_len / sector_size;
        if (nsec > 256u) nsec = 256u;
        bool got_pd = false;
        bool got_lvd = false;
        uint32_t lvd_sec = 0;
        uint32_t lvd_map_table_len = 0;
        uint32_t lvd_num_part_maps = 0;

        for (uint32_t i = 0; i < nsec; ++i) {
            const uint8_t* d = read_sector(static_cast<uint64_t>(vds_loc) + i);
            if (!d) break;
            const uint16_t tag_id = rd_le16(d);
            if (tag_id == kTagTd && valid_tag(d, kTagTd)) break;
            if (tag_id == kTagPd && valid_tag(d, kTagPd)) {
                const uint16_t pnum = rd_le16(d + 22u);
                const uint32_t pstart = rd_le32(d + 188u);
                const uint32_t plen = rd_le32(d + 192u);
                if (plen > 0) {
                    bool updated = false;
                    for (uint32_t p = 0; p < num_phys_parts; ++p) {
                        if (phys_parts[p].part_num == pnum) {
                            phys_parts[p].start = pstart;
                            phys_parts[p].len = plen;
                            updated = true;
                            break;
                        }
                    }
                    if (!updated && num_phys_parts < kMaxPhysParts) {
                        phys_parts[num_phys_parts++] = PhysPart{pnum, pstart, plen};
                    }
                    got_pd = true;
                }
            } else if (tag_id == kTagLvd && valid_tag(d, kTagLvd)) {
                const uint32_t lbs = rd_le32(d + 212u);
                if (lbs == 512u || lbs == 1024u || lbs == 2048u || lbs == 4096u) {
                    block_size = lbs;
                    fsd_lbn = rd_le32(d + 252u);
                    fsd_part_ref = rd_le16(d + 256u);
                    lvd_map_table_len = rd_le32(d + 264u);
                    lvd_num_part_maps = rd_le32(d + 268u);
                    lvd_sec = vds_loc + i;
                    got_lvd = true;
                }
            }
        }
        if (!got_pd || !got_lvd) return false;
        parse_lvd_part_maps(lvd_sec, lvd_map_table_len, lvd_num_part_maps);
        return init_partition_maps();
    }

    bool try_mount_sector_size(uint32_t ssz) {
        sector_size = ssz;
        invalidate_cache();
        static constexpr uint32_t kAvdpLocs[2] = {256u, 512u};
        for (uint32_t loc : kAvdpLocs) {
            const uint8_t* avdp = read_sector(loc);
            if (!avdp) continue;
            if (!valid_tag(avdp, kTagAvdp)) continue;
            if (rd_le32(avdp + 12) != loc) continue;

            const uint32_t mvds_len = rd_le32(avdp + 16);
            const uint32_t mvds_loc = rd_le32(avdp + 20);
            const uint32_t rvds_len = rd_le32(avdp + 24);
            const uint32_t rvds_loc = rd_le32(avdp + 28);

            if (!parse_vds(mvds_loc, mvds_len) && !parse_vds(rvds_loc, rvds_len)) {
                continue;
            }

            invalidate_cache();
            const uint8_t* fsd = read_block(fsd_part_ref, fsd_lbn);
            if (!fsd || !valid_tag(fsd, kTagFsd) || block_size < 416u) continue;
            const uint32_t root_icb_lbn = rd_le32(fsd + 404);
            const uint16_t root_icb_part = rd_le16(fsd + 408);
            if (!parse_icb(root_icb_lbn, root_icb_part, &root_entry) || !root_entry.is_dir()) continue;
            mounted = true;
            return true;
        }
        return false;
    }

    bool probe_and_mount(int32_t fd) {
        blk_fd = fd;
        mounted = false;
        if (try_mount_sector_size(2048u)) return true;
        if (try_mount_sector_size(512u)) return true;
        return false;
    }

    // Read bytes from an ICB's data stream given its FE/EFE block buffer.
    size_t read_icb_stream(const uint8_t* fe_src, const UdfEntry& ent,
                           uint16_t default_part_ref, uint32_t fallback_phys_idx,
                           uint64_t off, uint8_t* dst, size_t want) {
        if (!fe_src || off >= ent.info_len || want == 0) return 0;
        const uint64_t avail = ent.info_len - off;
        if (want > avail) want = static_cast<size_t>(avail);

        // Copy the FE/EFE block into a local buffer so reading data blocks cannot evict it.
        static uint8_t icb_buf[kSlotSize];
        if (fe_src != icb_buf) {
            const uint32_t copy_len = (block_size <= kSlotSize) ? block_size : kSlotSize;
            for (uint32_t i = 0; i < copy_len; ++i) icb_buf[i] = fe_src[i];
        }

        if (ent.ad_type == kAdInline) {
            const uint64_t lim = ent.ad_len;
            if (off >= lim) return 0;
            size_t n = static_cast<size_t>(lim - off);
            if (n > want) n = want;
            for (size_t i = 0; i < n; ++i) {
                dst[i] = icb_buf[ent.ad_off + static_cast<size_t>(off) + i];
            }
            return n;
        }

        const uint32_t ad_size = (ent.ad_type == kAdShort) ? 8u
                               : (ent.ad_type == kAdLong)  ? 16u : 0u;
        if (ad_size == 0) return 0;

        const uint8_t* ad_ptr = icb_buf + ent.ad_off;
        uint32_t ad_rem = ent.ad_len;
        uint16_t cur_part_ref = default_part_ref;
        uint64_t cur_pos = 0;
        size_t copied = 0;
        uint32_t aed_hops = 0;

        while (copied < want && ad_rem >= ad_size) {
            const uint32_t raw_len = rd_le32(ad_ptr);
            const uint32_t ext_type = raw_len >> 30;
            const uint32_t ext_len = raw_len & 0x3FFFFFFFu;
            const uint32_t ext_lbn = rd_le32(ad_ptr + 4u);
            const uint16_t ext_part = (ent.ad_type == kAdLong) ? rd_le16(ad_ptr + 8u) : cur_part_ref;
            ad_ptr += ad_size;
            ad_rem -= ad_size;

            if (ext_len == 0) break;

            if (ext_type == 3u) {
                // Continuation to an Allocation Extent Descriptor (tag 258).
                if (++aed_hops > 64u) break;
                const uint8_t* aed = (ext_part < num_part_maps)
                                   ? read_block(ext_part, ext_lbn)
                                   : read_phys_block(fallback_phys_idx, ext_lbn);
                if (!aed || !valid_tag(aed, kTagAed)) break;
                if (block_size < 24u) break;
                for (uint32_t i = 0; i < block_size; ++i) icb_buf[i] = aed[i];
                uint32_t next_len = rd_le32(icb_buf + 20u);
                if (next_len > block_size - 24u) next_len = block_size - 24u;
                ad_ptr = icb_buf + 24u;
                ad_rem = next_len;
                cur_part_ref = ext_part;
                continue;
            }

            const uint64_t ext_end = cur_pos + ext_len;
            const uint64_t target = off + copied;
            if (target < ext_end) {
                uint64_t in_ext = target - cur_pos;
                size_t chunk = static_cast<size_t>(ext_end - target);
                if (chunk > want - copied) chunk = want - copied;

                if (ext_type == 0u) {
                    const bool direct_phys = (ext_part < num_part_maps)
                        ? (part_maps[ext_part].type == PartMapType::kPhys &&
                           part_maps[ext_part].phys_idx < num_phys_parts)
                        : (fallback_phys_idx < num_phys_parts);
                    if (direct_phys && chunk > block_size && shm_buf) {
                        const uint32_t pidx = (ext_part < num_part_maps)
                            ? part_maps[ext_part].phys_idx : fallback_phys_idx;
                        const uint64_t part_base = static_cast<uint64_t>(phys_parts[pidx].start) * sector_size;
                        const uint64_t ext_base = part_base + static_cast<uint64_t>(ext_lbn) * block_size;
                        size_t done = 0;
                        while (done < chunk) {
                            const uint64_t cur = ext_base + in_ext + done;
                            const uint64_t sec_off = cur & ~511ULL;
                            const size_t in_sec = static_cast<size_t>(cur & 511ULL);
                            const size_t rem = chunk - done;
                            size_t rlen = (in_sec + rem + 511u) & ~static_cast<size_t>(511u);
                            if (rlen > kBulkBytes) rlen = kBulkBytes;
                            const usr::BlkBatchReq req{false, kBulkOff, sec_off, static_cast<uint32_t>(rlen)};
                            if (!link.batch(shm_id, nullptr, &req, 1u)) return copied + done;
                            size_t take = rlen - in_sec;
                            if (take > rem) take = rem;
                            __builtin_memcpy(dst + copied + done, shm_buf + kBulkOff + in_sec, take);
                            done += take;
                        }
                    } else {
                        size_t done = 0;
                        while (done < chunk) {
                            const uint32_t blk_idx = static_cast<uint32_t>((in_ext + done) / block_size);
                            const uint32_t blk_off = static_cast<uint32_t>((in_ext + done) % block_size);
                            size_t step = block_size - blk_off;
                            if (step > chunk - done) step = chunk - done;
                            const uint8_t* bp = (ext_part < num_part_maps)
                                              ? read_block(ext_part, ext_lbn + blk_idx)
                                              : read_phys_block(fallback_phys_idx, ext_lbn + blk_idx);
                            if (!bp) return copied + done;
                            __builtin_memcpy(dst + copied + done, bp + blk_off, step);
                            done += step;
                        }
                    }
                } else {
                    // Sparse / unrecorded extent reads as zeros.
                    __builtin_memset(dst + copied, 0, chunk);
                }
                copied += chunk;
            }
            cur_pos = ext_end;
        }
        return copied;
    }

    // Read bytes from an ICB's data stream (inline, short ADs, long ADs, plus AED chaining).
    size_t read_file_data(const UdfEntry& ent, uint64_t off, uint8_t* dst, size_t want) {
        if (off >= ent.info_len || want == 0) return 0;
        const uint8_t* fe = read_block(ent.icb_part_ref, ent.icb_lbn);
        if (!fe) return 0;
        const uint32_t fb_phys = (ent.icb_part_ref < num_part_maps)
                               ? part_maps[ent.icb_part_ref].phys_idx : 0u;
        return read_icb_stream(fe, ent, ent.icb_part_ref, fb_phys, off, dst, want);
    }

    // The target of a symbolic link from its path components (ECMA-167 4/14.16)
    bool read_link(const UdfEntry& ent, usr::Vec<char>& out) {
        usr::Vec<uint8_t> raw;
        if (ent.info_len > 8u * abi::kPathMax || !raw.resize(static_cast<size_t>(ent.info_len)) ||
            read_file_data(ent, 0, raw.data(), raw.size()) != raw.size()) return false;
        out.clear();
        for (size_t off = 0; off < raw.size();) {
            if (raw.size() - off < 4u || raw.size() - off - 4u < raw[off + 1u]) return false;
            const uint8_t type = raw[off], len = raw[off + 1u];
            char name[kNameBytes];
            size_t n = 0;
            if (type == 1u && len > 0) { // a place that writer and reader agreed upon
                off += 4u + len;
                continue;
            }
            const bool root = type == 1u || type == 2u;
            if (root) out.clear();
            else if (type == 3u) name[n++] = '.', name[n++] = '.';
            else if (type == 4u) name[n++] = '.';
            else if (type == 5u) n = decode_cs0(raw.data() + off + 4u, len, name, sizeof(name));
            else return false;
            if (!root && n == 0) return false;
            if ((root || (!out.empty() && out[out.size() - 1u] != '/')) && !out.push('/')) return false;
            if (!out.append(name, n)) return false;
            off += 4u + len;
        }
        return out.size() < abi::kPathMax;
    }

    bool dir_lookup(const UdfEntry& dir, const char* name, size_t nlen, UdfEntry* out) {
        uint64_t off = 0;
        uint8_t hdr[38];
        uint8_t fi_buf[256];
        char decoded[kNameBytes];
        while (off + 38u <= dir.info_len) {
            if (read_file_data(dir, off, hdr, 38u) < 38u) break;
            if (!valid_tag(hdr, kTagFid)) break;
            const uint8_t chars = hdr[18];
            const uint8_t l_fi  = hdr[19];
            const uint32_t icb_lbn = rd_le32(hdr + 24u);
            const uint16_t icb_part = rd_le16(hdr + 28u);
            const uint16_t l_iu = rd_le16(hdr + 36u);
            const uint64_t rec_len = (static_cast<uint64_t>(38u) + l_iu + l_fi + 3u) & ~3ULL;
            if (rec_len == 0 || off + 38u + l_iu + l_fi > dir.info_len) break;

            if ((chars & (kFidDeleted | kFidParent)) == 0 && l_fi > 0) {
                if (read_file_data(dir, off + 38u + l_iu, fi_buf, l_fi) == l_fi) {
                    const size_t dlen = decode_cs0(fi_buf, l_fi, decoded, sizeof(decoded));
                    if (name_eq(decoded, dlen, name, nlen)) {
                        return parse_icb(icb_lbn, icb_part, out);
                    }
                }
            }
            off += rec_len;
        }
        return false;
    }

    // What usr::walk() asks
    const UdfEntry& root() const { return root_entry; }
    static bool same(const UdfEntry& a, const UdfEntry& b) { return a.icb_lbn == b.icb_lbn && a.icb_part_ref == b.icb_part_ref; }
    static bool is_dir(const UdfEntry& n) { return n.is_dir(); }
    static usr::Owner owner(const UdfEntry& n) { return n.owner; }
    int32_t lookup(const UdfEntry& dir, const char* name, size_t len, UdfEntry& out) {
        return dir_lookup(dir, name, len, &out) ? abi::kErrOk : abi::kErrNoEnt;
    }
    static bool is_link(const UdfEntry& n) { return n.is_symlink(); }
    uint32_t file_size(const UdfEntry& n) {
        usr::Vec<char> target;
        if (n.is_symlink()) return read_link(n, target) ? static_cast<uint32_t>(target.size()) : 0u;
        return n.is_dir() ? 0u : static_cast<uint32_t>(n.info_len > UINT32_MAX ? UINT32_MAX : n.info_len);
    }
    void attributes(const UdfEntry& n, abi::FileAttributes& a) {
        const uint32_t size = file_size(n);
        a = {.inode = inode_of(n), .mode = n.is_dir() ? 0040000u : n.is_symlink() ? 0120000u : 0100000u, .size = size,
             .blocks = size / 512u + (size % 512u != 0), .block_size = block_size, .links = n.links, .uid = 0, .gid = 0,
             .atime = n.atime, .mtime = n.mtime, .ctime = n.ctime};
    }
    static uint32_t inode_of(const UdfEntry& n) { return n.unique_id ? n.unique_id : n.icb_lbn; }

    bool list_dir(const UdfEntry& dir, usr::DirText& out) {
        uint64_t off = 0;
        uint8_t hdr[38];
        uint8_t fi_buf[256];
        char decoded[kNameBytes];
        while (off + 38u <= dir.info_len) {
            if (read_file_data(dir, off, hdr, 38u) < 38u || !valid_tag(hdr, kTagFid)) return false;
            const uint8_t chars = hdr[18];
            const uint8_t l_fi  = hdr[19];
            const uint16_t l_iu = rd_le16(hdr + 36u);
            const uint64_t rec_len = (static_cast<uint64_t>(38u) + l_iu + l_fi + 3u) & ~3ULL;
            if (off + 38u + l_iu + l_fi > dir.info_len) return false;

            if ((chars & (kFidDeleted | kFidParent)) == 0 && l_fi > 0) {
                if (read_file_data(dir, off + 38u + l_iu, fi_buf, l_fi) != l_fi) return false;
                const size_t dlen = decode_cs0(fi_buf, l_fi, decoded, sizeof(decoded));
                if (dlen > 0) out.add(decoded, dlen, (chars & 0x02u) != 0);
            }
            off += rec_len;
        }
        return true;
    }
};

struct OpenFid {
    bool     used;
    bool     is_ctl;
    UdfEntry ent;
};

usr::OpenFiles<OpenFid> g_fids;
usr::ClientChains g_chains;

int32_t file_control(UdfFs& fs, abi::IoRing& ring, const abi::IpcMsg& msg) {
    const OpenFid* const file = msg.fid && g_fids.open(msg.fid) ? &g_fids[msg.fid - 1u] : nullptr;
    if (msg.fid && !file) return abi::kErrBadFd;
    if (file && file->is_ctl) return abi::kErrNotImpl;
    char* const page = map_client_shm(ring, static_cast<uint32_t>(msg.file_offset >> 32), 0, 4096);
    return usr::read_only_control(fs, ring, msg, file ? &file->ent : nullptr, page);
}

bool is_ctl_path(const char* p, size_t len) {
    while (len > 0 && p[0] == '/') { ++p; --len; }
    while (len > 0 && p[len - 1u] == '/') --len;
    return name_eq(p, len, ".ctl", 4u);
}

} // namespace

extern "C" [[gnu::section(".text.user_entry")]] void _start(uintptr_t /*task_id*/) {
    abi::IoRing ring;
    usr::ring_init(ring);
    usr::init_heap(&ring);

    constexpr uint32_t kCacheShmBytes = UdfFs::kShmBytes;
    const int32_t shm_id = usr::ring_call(ring, usr::make_sqe(abi::OpCode::kShmCreate, 0, 0, kCacheShmBytes, 0, 100));
    char* shm_buf = shm_id > 0 ? reinterpret_cast<char*>(usr::shm_map(ring, static_cast<uint32_t>(shm_id), kCacheShmBytes)) : nullptr;

    static UdfFs fs{};
    fs.ring = &ring;
    fs.shm_id = static_cast<uint32_t>(shm_id);
    fs.shm_buf = shm_buf;

    // Serves nothing but the volume that mount names.
    const usr::MountArgs args(ring);
    const char* const at = args.at ? args.at : "/udf";
    char dev_path[usr::kDevicePath]{};
    const int32_t dev = args.open(ring, &dev_path);
    if (dev < 0 || !fs.link.init(ring, dev_path, args.open_flags(), dev) || !fs.probe_and_mount(dev)) usr::exit(ring, 1);
    fs.blk_fd = dev;

    auto serve = usr::make_sqe(abi::OpCode::kServe, 0, reinterpret_cast<uintptr_t>(at),
        static_cast<uint32_t>(usr::cstr_len(at)), abi::kServePrefix | abi::kServeBatch | abi::kServeFiles |
        abi::kServeFsSpace | abi::kServeFileControl | abi::kServeReadOnly, 103);
    usr::set_serve_fstype(serve, "udf");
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
            usr::IpcPathView pv(ring, msg);
            UdfEntry ent{};
            if (usr::is_fs_space(pv)) {
                reply_status = usr::open_fs_space(msg.file_offset);
            } else if (!pv.ok()) {
                reply_status = abi::kErrInval;
            } else if (is_ctl_path(pv.data(), pv.len())) {
                const int32_t slot = g_fids.free_slot();
                if ((msg.file_offset & abi::kOpenWrite) != 0) {
                    reply_status = abi::kErrPerm;
                } else if (slot < 0) {
                    reply_status = abi::kErrNoMem;
                } else {
                    g_fids[slot] = OpenFid{true, true, UdfEntry{}};
                    reply_status = slot + 1;
                }
            } else if ((reply_status = usr::open_read_only(fs, usr::Client(ring, msg), pv, msg.file_offset, ent)) == abi::kErrOk) {
                const int32_t slot = g_fids.free_slot();
                if (slot < 0) {
                    reply_status = abi::kErrNoMem;
                } else {
                    g_fids[slot] = OpenFid{true, false, ent};
                    reply_status = slot + 1;
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kRead)) {
            const uint32_t fid = msg.fid;
            if (fid == usr::kFsSpaceFid) {
                char* dst = msg.shm_id ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                reply_status = usr::read_fs_space(msg, dst,
                    {.blocks = fs.part_len, .block_size = fs.block_size}, args.dev);
            } else if (!g_fids.open(fid)) {
                reply_status = abi::kErrBadFd;
            } else {
                char* dst = (msg.shm_id != 0) ? map_client_shm(ring, msg.shm_id, msg.shm_offset, msg.len) : nullptr;
                if (!dst) {
                    reply_status = abi::kErrInval;
                } else if (g_fids[fid - 1u].is_ctl) {
                    char info[128];
                    const size_t ilen = usr::fmt_buf(info, "udf ssz=%u bsz=%u part=%u blocks=%u map=%s\n",
                                                     fs.sector_size, fs.block_size, fs.part_start, fs.part_len,
                                                     fs.active_map_name());
                    reply_status = static_cast<int32_t>(
                        usr::read_slice(info, ilen, msg.file_offset, dst + msg.shm_offset, msg.len));
                } else {
                    const UdfEntry& e = g_fids[fid - 1u].ent;
                    if (e.is_dir()) {
                        reply_status = g_fids.read_dir(fid, msg.file_offset, dst + msg.shm_offset, msg.len, [&](usr::DirText& out) {
                            return fs.list_dir(e, out) ? abi::kErrOk : abi::kErrIo;
                        });
                    } else {
                        const size_t got = fs.read_file_data(
                            e, msg.file_offset,
                            reinterpret_cast<uint8_t*>(dst + msg.shm_offset), msg.len);
                        if (got < msg.len) dst[msg.shm_offset + got] = '\0';
                        reply_status = got || !msg.len || msg.file_offset >= e.info_len ? static_cast<int32_t>(got)
                                                                                        : static_cast<int32_t>(abi::kErrIo);
                    }
                }
            }
        } else if (op == static_cast<uint32_t>(abi::OpCode::kClose)) {
            const uint32_t fid = msg.fid;
            g_fids.close(fid);
            if (use_last_fid && ch) ch->fid = 0;
        } else if (op == static_cast<uint32_t>(abi::OpCode::kStat)) {
            usr::IpcPathView pv(ring, msg);
            UdfEntry ent{};
            bool is_ctl = false;
            bool found = g_fids.open(msg.fid);
            if (found) {
                is_ctl = g_fids[msg.fid - 1u].is_ctl;
                ent = g_fids[msg.fid - 1u].ent;
            } else if (msg.fid == 0 && pv.ok()) {
                if (is_ctl_path(pv.data(), pv.len())) {
                    is_ctl = true;
                    found = true;
                } else {
                    usr::Walked<UdfEntry> w;
                    reply_status = usr::walk(fs, usr::Client(ring, msg), pv.data(), pv.len(), !(msg.file_offset & abi::kStatNoFollow), w);
                    ent = w.node;
                    found = reply_status == abi::kErrOk;
                }
            }
            if (!found) {
                if (reply_status == abi::kErrOk) reply_status = abi::kErrNoEnt;
            } else {
                const uint32_t kind = is_ctl ? 4u : ent.is_dir() ? 2u : ent.is_symlink() ? 3u : 1u;
                const uint32_t size = is_ctl ? 0u : fs.file_size(ent);
                abi::StatInfo st{};
                st.inode = is_ctl ? 0u : UdfFs::inode_of(ent);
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
        } else if (op == static_cast<uint32_t>(abi::OpCode::kFileControl)) {
            reply_status = file_control(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kMkdir) ||
                   op == static_cast<uint32_t>(abi::OpCode::kUnlink) ||
                   op == static_cast<uint32_t>(abi::OpCode::kRename) || op == static_cast<uint32_t>(abi::OpCode::kLink)) {
            reply_status = usr::refuse_change<UdfEntry>(fs, ring, msg);
        } else if (op == static_cast<uint32_t>(abi::OpCode::kWrite) ||
                   op == static_cast<uint32_t>(abi::OpCode::kFtruncate)) {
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
        usr::reply_link(reply);
        usr::ring_call(ring, reply);
    }
}
