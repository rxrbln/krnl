// Partition tables: Apple Partition Map, GPT and MBR with logical partitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "blk-srv/partitions.h"
#include "common/crc32.h"
#include "fs/part.h"
#include "fs/uuid.h"

namespace blk {
namespace {

constexpr uint32_t kMaxEntries = 256; // of a table; more are not plausible
constexpr uint32_t kGptTableBytes = 1u << 20;

struct Reader {
    BlkDev* dev;
    abi::IoRing& ring;
    uint32_t ss;
    bool read(uint64_t lba, uint8_t (&buf)[4096]) const {
        return dev->read_sector(dev, ring, lba, reinterpret_cast<char*>(buf), ss);
    }
};

void add(usr::Vec<Partition>* out, uint32_t number, uint64_t start, uint64_t count, const char* label, const uint8_t* guid = nullptr, uint32_t disk = 0) {
    if (!count) return;
    Partition p{number, start, count, {}, {}, -1};
    if (guid) {
        uuid::format_guid(guid, p.uuid);
    } else if (disk) {
        char mbr_id[12];
        uuid::format_mbr_partuuid(disk, number, mbr_id);
        __builtin_memcpy(p.uuid, mbr_id, sizeof(mbr_id));
    }
    for (size_t i = 0; i + 1u < sizeof(p.label) && label[i]; ++i) p.label[i] = label[i];
    (void)out->push(p);
}

bool starts_with(const uint8_t* p, const char* s) { return __builtin_memcmp(p, s, usr::cstr_len(s)) == 0; }

// "ER" Driver Descriptor Map at block 0 or "PM" at block 1
bool read_apm(const Reader& r, const uint8_t* sec0, usr::Vec<Partition>* out) {
    if (r.ss == 0u || r.ss > 4096u) return false;
    uint32_t per_block = 1;
    if (starts_with(sec0, "ER")) {
        const uint32_t dd_blk = abi::rd_be16(sec0 + part::kApmDdmBlkSzOff);
        if (dd_blk > r.ss && (dd_blk % r.ss) == 0u) per_block = dd_blk / r.ss;
    }
    if (per_block == 0u || per_block > 8u) return false;
    uint8_t s[4096]{};
    if (!r.read(per_block, s) || !starts_with(s, "PM")) return false;
    const uint32_t entries = abi::rd_be32(s + part::kApmMapCountOff);
    if (!entries || entries > kMaxEntries) return false;
    const uint64_t max_lba = r.dev && r.dev->sectors ? r.dev->sectors : ~uint64_t{0} / r.ss;
    uint32_t number = 0;
    for (uint32_t i = 0; i < entries && r.read(static_cast<uint64_t>(1u + i) * per_block, s) && starts_with(s, "PM"); ++i) {
        s[part::kApmPTypeOff + 32u] = 0;
        if (starts_with(s + part::kApmPTypeOff, "Apple_Free")) continue;
        const uint64_t start = static_cast<uint64_t>(abi::rd_be32(s + part::kApmPStartOff)) * per_block;
        const uint64_t count = static_cast<uint64_t>(abi::rd_be32(s + part::kApmPCountOff)) * per_block;
        if (count == 0u || start >= max_lba || count > max_lba - start) continue;
        add(out, ++number, start, count, reinterpret_cast<const char*>(s + part::kApmPTypeOff));
    }
    return true;
}

const char* gpt_label(uint32_t type) {
    switch (type) { // first field of the GUID
    case 0xC12A7328u: return "EFI_System";
    case 0x0FC63DAFu: return "Linux_FS";
    case 0xEBD0A0A2u: return "Basic_Data";
    case 0x48465300u: return "Apple_HFS+";
    default: return "GPT_Part";
    }
}

// Behind a protective MBR
bool read_gpt_at(const Reader& r, uint64_t lba, usr::Vec<Partition>* out) {
    uint8_t s[4096]{};
    if (!r.read(lba, s) || !part::has_gpt_header(s)) return false;
    const uint32_t header_size = abi::rd_le32(s + part::kGptHeaderSizeOff);
    if (header_size < part::kGptHeaderSize || header_size > r.ss) return false;
    const uint64_t table = abi::rd_le64(s + part::kGptPartLbaOff);
    const uint32_t entries = abi::rd_le32(s + part::kGptEntriesOff), size = abi::rd_le32(s + part::kGptEntSizeOff);
    if (size < 128u || size > r.ss || (r.ss % size) != 0u || !entries || entries > kGptTableBytes / size) return false;
    const uint64_t max_lba = r.dev && r.dev->sectors ? r.dev->sectors : ~uint64_t{0} / r.ss;
    const uint64_t bytes = static_cast<uint64_t>(entries) * size;
    if (table >= max_lba || bytes > (max_lba - table) * r.ss) return false;
    const uint32_t want_header = abi::rd_le32(s + part::kGptCrcOff);
    const uint32_t want_entries = abi::rd_le32(s + part::kGptEntCrcOff);
    abi::wr_le32(s + part::kGptCrcOff, 0);
    if ((usr::crc32(~0u, s, header_size) ^ ~0u) != want_header) return false;

    usr::Vec<Partition> found;
    uint32_t crc = ~0u, left = static_cast<uint32_t>(bytes), number = 0;
    for (uint64_t sec = 0; left; ++sec) {
        if (!r.read(table + sec, s)) return false;
        const uint32_t n = left < r.ss ? left : r.ss;
        crc = usr::crc32(crc, s, n);
        left -= n;
        const uint32_t here = n / size;
        for (uint32_t i = 0; i < here && number < kMaxEntries; ++i) {
            const uint8_t* e = s + i * size;
            const uint64_t first = abi::rd_le64(e + part::kGptEntFirstOff), last = abi::rd_le64(e + part::kGptEntLastOff);
            if (!(abi::rd_le64(e) | abi::rd_le64(e + 8)) || !first || last < first) continue;
            if (first >= max_lba || last >= max_lba) continue;
            const uint64_t count = last - first + 1u;
            if (count == 0u || count > max_lba - first) continue;
            add(&found, ++number, first, count, gpt_label(abi::rd_le32(e)), e + part::kGptEntUuidOff);
        }
    }
    if ((crc ^ ~0u) != want_entries) return false;
    for (const Partition& p : found) (void)out->push(p);
    return true;
}

// The last sector of the disk has a second header, for a damaged first one.
bool read_gpt(const Reader& r, const uint8_t* sec0, usr::Vec<Partition>* out) {
    if (!part::is_protective_mbr(sec0)) return false;
    return read_gpt_at(r, part::kGptHeaderLba, out) ||
           (r.dev && r.dev->sectors > 2u && read_gpt_at(r, r.dev->sectors - 1u, out));
}

const char* mbr_label(uint8_t type) {
    switch (type) {
    case part::kMbrTypeLinux:  return "Linux";
    case part::kMbrTypeFat32:
    case part::kMbrTypeFat32L: return "FAT32";
    case part::kMbrTypeEfi:    return "EFI";
    default: return "MBR";
    }
}

void read_mbr(const Reader& r, const uint8_t* sec0, usr::Vec<Partition>* out) {
    const uint32_t disk = abi::rd_le32(sec0 + part::kMbrDiskSigOff);
    const uint64_t max_lba = r.dev && r.dev->sectors ? r.dev->sectors : ~uint64_t{0} / r.ss;
    uint32_t extended = 0, ext_len = 0;
    for (uint32_t i = 0; i < part::kMbrPartCount; ++i) {
        const uint8_t* e = sec0 + part::kMbrTableOff + i * part::kMbrEntrySize;
        const uint8_t type = e[part::kMbrEntTypeOff];
        const uint64_t lba = abi::rd_le32(e + part::kMbrEntLbaOff), cnt = abi::rd_le32(e + part::kMbrEntCountOff);
        if (!type || type == part::kMbrTypeGpt || !cnt || lba >= max_lba || cnt > max_lba - lba) continue;
        if (type == part::kMbrTypeExt || type == part::kMbrTypeExtLba) { extended = static_cast<uint32_t>(lba); ext_len = static_cast<uint32_t>(cnt); }
        else add(out, i + 1u, lba, cnt, mbr_label(type), nullptr, disk);
    }
    // Logical partitions form a chain, numbered from 5.
    uint64_t at = extended;
    const uint64_t ext_end = static_cast<uint64_t>(extended) + ext_len;
    uint8_t s[4096]{};
    uint64_t seen[kMaxEntries]{};
    uint32_t nseen = 0;
    for (uint32_t number = 5, i = 0; extended && i < kMaxEntries && at < ext_end && at < max_lba && r.read(at, s) && part::has_mbr_sig(s); ++i) {
        bool loop = false;
        for (uint32_t k = 0; k < nseen; ++k) if (seen[k] == at) { loop = true; break; }
        if (loop) break;
        seen[nseen++] = at;
        const uint8_t* e = s + part::kMbrTableOff, *next = e + part::kMbrEntrySize;
        const uint64_t p_off = abi::rd_le32(e + part::kMbrEntLbaOff), p_cnt = abi::rd_le32(e + part::kMbrEntCountOff);
        if (e[part::kMbrEntTypeOff] && p_cnt && p_off < max_lba - at && p_cnt <= max_lba - (at + p_off))
            add(out, number++, at + p_off, p_cnt, "Logical", nullptr, disk);
        if (!next[part::kMbrEntTypeOff] || !abi::rd_le32(next + part::kMbrEntLbaOff)) break;
        const uint64_t next_at = static_cast<uint64_t>(extended) + abi::rd_le32(next + part::kMbrEntLbaOff);
        at = next_at;
    }
}

} // namespace

const char* read_partitions(BlkDev* dev, abi::IoRing& ring, usr::Vec<Partition>* out) {
    const uint32_t ss = (dev && dev->sector_size >= 512u && dev->sector_size <= 4096u) ? dev->sector_size : 512u;
    if (dev && dev->fixed_parts) {
        for (uint32_t i = 0; i < dev->fixed_part_count; ++i) {
            const FixedPart& p = dev->fixed_parts[i];
            if (p.start < dev->sectors && p.count <= dev->sectors - p.start) add(out, i + 1u, p.start, p.count ? p.count : dev->sectors - p.start, p.label);
        }
        return "fixed";
    }
    const Reader r{dev, ring, ss};
    uint8_t sec0[4096]{};
    if (!r.read(0, sec0)) return "none";
    if (read_apm(r, sec0, out)) return "APM";
    if (!part::has_mbr_sig(sec0)) return "none";
    if (read_gpt(r, sec0, out)) return "GPT";
    read_mbr(r, sec0, out);
    return "MBR";
}

} // namespace blk
