// Partition tables: Apple Partition Map, GPT and MBR with logical partitions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "blk-srv/partitions.h"

namespace blk {
namespace {

constexpr uint32_t kMaxEntries = 256; // of a table; more are not plausible

struct Reader {
    BlkDev* dev;
    abi::IoRing& ring;
    uint32_t ss;
    bool read(uint64_t lba, uint8_t (&buf)[4096]) const {
        return dev->read_sector(dev, ring, lba, reinterpret_cast<char*>(buf), ss);
    }
};

size_t put_hex(char* out, size_t at, uint32_t v, uint32_t digits) {
    while (digits-- > 0) out[at++] = "0123456789abcdef"[v >> (digits * 4u) & 15u];
    return at;
}

// The first three fields of a GUID are little endian.
void format_guid(const uint8_t* g, char (&out)[37]) {
    size_t at = put_hex(out, 0, abi::rd_le32(g), 8);
    out[at++] = '-', at = put_hex(out, at, abi::rd_le16(g + 4), 4);
    out[at++] = '-', at = put_hex(out, at, abi::rd_le16(g + 6), 4);
    for (uint32_t i = 8; i < 16u; ++i) {
        if (i == 8u || i == 10u) out[at++] = '-';
        at = put_hex(out, at, g[i], 2);
    }
    out[at] = 0;
}

void add(usr::Vec<Partition>* out, uint32_t number, uint64_t start, uint64_t count, const char* label, const uint8_t* guid = nullptr, uint32_t disk = 0) {
    if (!count) return;
    Partition p{number, start, count, {}, {}, -1};
    if (guid) {
        format_guid(guid, p.uuid);
    } else if (disk) {
        const size_t at = put_hex(p.uuid, 0, disk, 8);
        p.uuid[at] = '-';
        (void)put_hex(p.uuid, at + 1u, number, 2);
    }
    for (size_t i = 0; i + 1u < sizeof(p.label) && label[i]; ++i) p.label[i] = label[i];
    (void)out->push(p);
}

bool has_signature(const uint8_t* sec) { return sec[510] == 0x55u && sec[511] == 0xAAu; }
bool starts_with(const uint8_t* p, const char* s) { return __builtin_memcmp(p, s, usr::cstr_len(s)) == 0; }

// "ER" Driver Descriptor Map at block 0 or "PM" at block 1
bool read_apm(const Reader& r, const uint8_t* sec0, usr::Vec<Partition>* out) {
    uint32_t per_block = 1;
    if (starts_with(sec0, "ER")) {
        const uint32_t dd_blk = abi::rd_be16(sec0 + 2);
        if (dd_blk > r.ss && (dd_blk % r.ss) == 0u) per_block = dd_blk / r.ss;
    }
    uint8_t s[4096]{};
    if (!r.read(per_block, s) || !starts_with(s, "PM")) return false;
    const uint32_t entries = abi::rd_be32(s + 4);
    if (!entries || entries > kMaxEntries) return false;
    uint32_t number = 0;
    for (uint32_t i = 0; i < entries && r.read((1u + i) * per_block, s) && starts_with(s, "PM"); ++i) {
        s[48 + 32] = 0;
        if (starts_with(s + 48, "Apple_Free")) continue;
        add(out, ++number, static_cast<uint64_t>(abi::rd_be32(s + 8)) * per_block, static_cast<uint64_t>(abi::rd_be32(s + 12)) * per_block,
            reinterpret_cast<const char*>(s + 48));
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
bool read_gpt(const Reader& r, const uint8_t* sec0, usr::Vec<Partition>* out) {
    bool protective = false;
    for (uint32_t i = 0; i < 4u; ++i) protective |= sec0[446u + i * 16u + 4u] == 0xEEu;
    uint8_t s[4096]{};
    if (!protective || !r.read(1, s) || !starts_with(s, "EFI PART")) return false;
    const uint64_t table = abi::rd_le64(s + 72);
    const uint32_t entries = abi::rd_le32(s + 80), size = abi::rd_le32(s + 84);
    if (size < 128u || size > r.ss || (r.ss % size) != 0u || !entries) return false;
    const uint32_t per_sector = r.ss / size;
    const uint64_t max_lba = r.dev && r.dev->sectors ? r.dev->sectors : ~uint64_t{0} / r.ss;
    uint32_t number = 0;
    for (uint32_t i = 0; i < entries && i < kMaxEntries; ++i) {
        const uint64_t sec_off = i / per_sector;
        if (table > max_lba || sec_off >= max_lba - table) break;
        if (i % per_sector == 0u && !r.read(table + sec_off, s)) break;
        const uint8_t* e = s + (i % per_sector) * size;
        const uint64_t first = abi::rd_le64(e + 32), last = abi::rd_le64(e + 40);
        if (!(abi::rd_le64(e) | abi::rd_le64(e + 8)) || !first || last < first) continue;
        if (first >= max_lba || last >= max_lba) continue;
        const uint64_t count = last - first + 1u;
        if (count == 0u || count > max_lba - first) continue;
        add(out, ++number, first, count, gpt_label(abi::rd_le32(e)), e + 16);
    }
    return true;
}

const char* mbr_label(uint8_t type) {
    switch (type) {
    case 0x83u: return "Linux";
    case 0x0Bu:
    case 0x0Cu: return "FAT32";
    case 0xEFu: return "EFI";
    default: return "MBR";
    }
}

void read_mbr(const Reader& r, const uint8_t* sec0, usr::Vec<Partition>* out) {
    const uint32_t disk = abi::rd_le32(sec0 + 440);
    const uint64_t max_lba = r.dev && r.dev->sectors ? r.dev->sectors : ~uint64_t{0} / r.ss;
    uint32_t extended = 0, ext_len = 0;
    for (uint32_t i = 0; i < 4u; ++i) {
        const uint8_t* e = sec0 + 446u + i * 16u;
        const uint8_t type = e[4];
        const uint64_t lba = abi::rd_le32(e + 8), cnt = abi::rd_le32(e + 12);
        if (!type || !cnt || lba >= max_lba || cnt > max_lba - lba) continue;
        if (type == 0x05u || type == 0x0Fu) { extended = static_cast<uint32_t>(lba); ext_len = static_cast<uint32_t>(cnt); }
        else add(out, i + 1u, lba, cnt, mbr_label(type), nullptr, disk);
    }
    // Logical partitions form a chain, numbered from 5.
    uint64_t at = extended;
    const uint64_t ext_end = static_cast<uint64_t>(extended) + ext_len;
    uint8_t s[4096]{};
    uint64_t seen[kMaxEntries]{};
    uint32_t nseen = 0;
    for (uint32_t number = 5, i = 0; extended && i < kMaxEntries && at < ext_end && at < max_lba && r.read(at, s) && has_signature(s); ++i) {
        bool loop = false;
        for (uint32_t k = 0; k < nseen; ++k) if (seen[k] == at) { loop = true; break; }
        if (loop) break;
        seen[nseen++] = at;
        const uint8_t* e = s + 446, *next = e + 16;
        const uint64_t p_off = abi::rd_le32(e + 8), p_cnt = abi::rd_le32(e + 12);
        if (e[4] && p_cnt && p_off < max_lba - at && p_cnt <= max_lba - (at + p_off))
            add(out, number++, at + p_off, p_cnt, "Logical", nullptr, disk);
        if (!next[4] || !abi::rd_le32(next + 8)) break;
        const uint64_t next_at = static_cast<uint64_t>(extended) + abi::rd_le32(next + 8);
        if (next_at <= at) break;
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
    if (!has_signature(sec0)) return "none";
    if (read_gpt(r, sec0, out)) return "GPT";
    read_mbr(r, sec0, out);
    return "MBR";
}

} // namespace blk
