// Raw NAND flash: what ONFI and JEDEC parameter pages and the ID bytes of the makers say about a chip
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "nand/nand.h"

namespace blk::nand {
namespace {

// Linux drivers/mtd/nand/raw/internals.h:18-33
constexpr uint8_t kToshiba = 0x98, kSamsung = 0xEC, kHynix = 0xAD, kMicron = 0x2C, kSandisk = 0x45, kMacronix = 0xC2;
constexpr uint8_t kIntel = 0x89, kWinbond = 0xEF, kSpansion = 0x01, kEsmt = 0xC8, kSt = 0x20;

uint16_t crc16(const uint8_t* p, uint32_t bytes) {
    uint32_t crc = 0x4F4Eu;
    while (bytes--) {
        crc ^= static_cast<uint32_t>(*p++) << 8;
        for (uint32_t i = 0; i < 8u; ++i) crc = (crc << 1) ^ (crc & 0x8000u ? 0x8005u : 0u);
    }
    return static_cast<uint16_t>(crc);
}

bool intact(const uint8_t* page, uint32_t bytes) { return crc16(page, bytes - 2u) == abi::rd_le16(page + bytes - 2u); }

// The first intact copy, else what most of them say of each bit
bool pick_copy(const uint8_t* copies, uint32_t bytes, usr::Vec<uint8_t>& out) {
    if (!out.resize(bytes)) return false;
    for (uint32_t k = 0; k < kParamCopies; ++k) {
        if (!intact(copies + k * bytes, bytes)) continue;
        __builtin_memcpy(out.data(), copies + k * bytes, bytes);
        return true;
    }
    static_assert(kParamCopies == 3u);
    for (uint32_t i = 0; i < bytes; ++i) {
        const uint8_t a = copies[i], b = copies[i + bytes], c = copies[i + 2u * bytes];
        out[i] = static_cast<uint8_t>((a & b) | (a & c) | (b & c));
    }
    return intact(out.data(), bytes);
}

uint32_t floor_pow2(uint32_t v) { return v ? 1u << (31u - static_cast<uint32_t>(__builtin_clz(v))) : 0u; }

void copy_model(Geometry& g, const uint8_t* from) {
    uint32_t n = 20u;
    while (n && (from[n - 1u] == ' ' || !from[n - 1u])) --n;
    for (uint32_t i = 0; i < n; ++i) g.model[i] = static_cast<char>(from[i] >= 0x20u && from[i] < 0x7Fu ? from[i] : '?');
    g.model[n] = 0;
}

// The memory organization block is the same in both kinds of page up to lun_count (Linux onfi.h:63-82, jedec.h:48-62).
void copy_organization(Geometry& g, const uint8_t* p) {
    copy_model(g, p + 44);
    g.page_bytes = abi::rd_le32(p + 80);
    g.oob_bytes = abi::rd_le16(p + 84);
    g.pages_per_block = floor_pow2(abi::rd_le32(p + 92));
    g.blocks = floor_pow2(abi::rd_le32(p + 96)) * p[100];
    g.bits_per_cell = p[102];
}

// Sizes of chips with large pages and an 8-bit bus by their second ID byte, nand_ids.c:107-171
struct Capacity {
    uint8_t  id;
    uint32_t mib;
};
constexpr Capacity kCapacities[] = {
    {0xA1, 128}, {0xF1, 128}, {0xD1, 128}, {0xAA, 256}, {0xDA, 256}, {0xAC, 512}, {0xDC, 512}, {0xA3, 1024}, {0xD3, 1024},
    {0xA5, 2048}, {0xD5, 2048}, {0xA7, 4096}, {0xD7, 4096}, {0xAE, 8192}, {0xDE, 8192}, {0x1A, 16384}, {0x3A, 16384},
    {0x1C, 32768}, {0x3C, 32768}, {0x1E, 65536}, {0x3E, 65536},
};

// Chips whose ID bytes do not follow the scheme of their maker, nand_ids.c:30-71
struct Listed {
    uint8_t  id[8], id_len;
    char     model[sizeof(Geometry::model)];
    uint32_t page, oob, block_kib, mib;
    uint8_t  strength;
    uint16_t step;
    bool     scrambling;
};
constexpr Listed kListed[] = {
    {{0x98, 0xD1, 0x90, 0x15, 0x76, 0x14, 0x01, 0x00}, 8, "TC58NVG0S3E", 2048, 64, 128, 128, 1, 512, false},
    {{0x98, 0xDC, 0x90, 0x26, 0x76, 0x15, 0x01, 0x08}, 8, "TC58NVG2S0F", 4096, 224, 256, 512, 4, 512, false},
    {{0x98, 0xDC, 0x90, 0x26, 0x76, 0x16, 0x08, 0x00}, 8, "TC58NVG2S0H", 4096, 256, 256, 512, 8, 512, false},
    {{0x98, 0xD3, 0x90, 0x26, 0x76, 0x15, 0x02, 0x08}, 8, "TC58NVG3S0F", 4096, 232, 256, 1024, 4, 512, false},
    {{0x98, 0xD7, 0x94, 0x32, 0x76, 0x56, 0x09, 0x00}, 8, "TC58NVG5D2", 8192, 640, 1024, 4096, 40, 1024, false},
    {{0x98, 0xDE, 0x94, 0x82, 0x76, 0x56, 0x04, 0x20}, 8, "TC58NVG6D2", 8192, 640, 2048, 8192, 40, 1024, false},
    {{0x45, 0xDE, 0x94, 0x93, 0x76, 0x57, 0, 0}, 6, "SDTNQGAMA", 16384, 1280, 4096, 8192, 40, 1024, false},
    {{0x45, 0xDE, 0x94, 0x93, 0x76, 0x50, 0, 0}, 6, "SDTNRGAMA", 16384, 1280, 4096, 8192, 40, 1024, false},
    {{0xAD, 0xDE, 0x94, 0xDA, 0x74, 0xC4, 0, 0}, 6, "H27UCG8T2ATR-BC", 8192, 640, 2048, 8192, 40, 1024, true},
    {{0xAD, 0xDE, 0x14, 0xA7, 0x42, 0x4A, 0, 0}, 6, "H27UCG8T2ETR-BC", 16384, 1664, 4096, 8192, 40, 1024, true},
    {{0x98, 0xDC, 0x91, 0x15, 0x76, 0, 0, 0}, 5, "TH58NVG2S3HBAI4", 2048, 128, 128, 512, 8, 512, false},
    {{0x98, 0xD3, 0x91, 0x26, 0x76, 0, 0, 0}, 5, "TH58NVG3S0HBAI4", 4096, 256, 256, 1024, 8, 512, false},
};

// nand_base.c:4881-4910; false for a 16-bit bus
bool decode_common(Geometry& g, uint32_t* block) {
    const uint32_t ext = g.id[3];
    g.page_bytes = 1024u << (ext & 3u);
    g.oob_bytes = (8u << (ext >> 2 & 1u)) * (g.page_bytes / 512u);
    *block = 65536u << (ext >> 4 & 3u);
    return !(ext >> 6 & 1u);
}

// nand_samsung.c:21-95
bool decode_samsung_mlc(Geometry& g, uint32_t* block) {
    static constexpr uint16_t kOob[8] = {0, 128, 218, 400, 436, 512, 640, 0};
    static constexpr uint8_t kStrength[8] = {1, 2, 4, 8, 16, 24, 40, 60};
    const uint32_t ext = g.id[3], level = g.id[4] >> 4 & 7u;
    g.page_bytes = 2048u << (ext & 3u);
    g.oob_bytes = kOob[(ext >> 4 & 4u) | (ext >> 2 & 3u)];
    *block = 131072u << ((ext >> 5 & 4u) | (ext >> 4 & 3u));
    g.need_strength = kStrength[level];
    g.need_step = level < 5u ? 512u : 1024u;
    return g.oob_bytes != 0;
}

// nand_hynix.c:400-660
bool decode_hynix_mlc(Geometry& g, bool jedec_id, uint32_t* block) {
    static constexpr uint16_t kOob[8] = {128, 224, 448, 64, 32, 16, 640, 0}, kOobJedec[8] = {2048, 1664, 1024, 640, 0, 0, 0, 0};
    static constexpr uint8_t kStrengthJedec[8] = {0, 4, 24, 32, 40, 50, 60, 0};
    const uint32_t ext = g.id[3], level = g.id[4] >> 4 & 7u, oob = (ext >> 2 & 3u) | (ext >> 4 & 4u);
    g.page_bytes = 2048u << (ext & 3u);
    *block = (ext & 0x80u ? 1048576u : 131072u) << (ext >> 4 & 3u);
    if (jedec_id) {
        g.oob_bytes = kOobJedec[oob];
        g.need_strength = kStrengthJedec[level];
        g.need_step = 1024u;
        g.scrambling = g.id[5] >> 4 > 0;
        return g.oob_bytes != 0;
    }
    const uint32_t process = g.id[5] & 7u;
    g.oob_bytes = kOob[oob];
    if (g.id[1] == 0xDEu) g.oob_bytes = g.oob_bytes * g.page_bytes / 8192u;
    if (process < 3u) {
        g.need_strength = level < 5u ? 1u << level : level < 7u ? 24u : 0u;
        g.need_step = level < 5u ? 512u : level == 5u ? 2048u : 1024u;
    } else {
        g.need_strength = !level ? 0u : level < 5u ? 1u << (level - 1u) : 24u + 8u * (level - 5u);
        g.need_step = level < 5u ? 512u : 1024u;
    }
    g.scrambling = process > 2u;
    return g.oob_bytes != 0;
}

bool pow2(uint32_t v) { return v && !(v & (v - 1u)); }

} // namespace

bool Geometry::plausible() const {
    return pow2(page_bytes) && page_bytes >= 2048u && page_bytes <= 16384u && oob_bytes >= 64u && oob_bytes <= page_bytes / 2u &&
           pow2(pages_per_block) && pages_per_block >= 32u && pages_per_block <= 1024u && blocks > 4u && blocks <= 1u << 20 &&
           uint64_t{blocks} * pages_per_block < 1u << 24;
}

// SLC chips that say nothing get the most that others of them want.
bool Geometry::served_by(const EccCode& c) const {
    const bool known = need_strength && need_step;
    if (!known && bits_per_cell > 1u) return false;
    const uint32_t bits = known ? need_strength : 4u, step = known ? need_step : 512u;
    return c.strength >= bits && c.strength * step >= bits * c.step;
}

// READ ID of Micron's SLC chips, the highest bit of the fifth byte
bool Geometry::own_ecc_on() const { return id[0] == kMicron && bits_per_cell == 1u && id_len >= 5u && id[4] >> 7; }

const char* maker_name(uint8_t id) {
    switch (id) {
    case kToshiba: return "Toshiba";
    case kSamsung: return "Samsung";
    case kHynix: return "Hynix";
    case kMicron: return "Micron";
    case kSandisk: return "SanDisk";
    case kMacronix: return "Macronix";
    case kIntel: return "Intel";
    case kWinbond: return "Winbond";
    case kSpansion: return "Spansion";
    case kEsmt: return "ESMT";
    case kSt: return "ST";
    default: return "unknown maker";
    }
}

// Offsets of struct nand_onfi_params, Linux include/linux/mtd/onfi.h:52-126
bool decode_onfi(const uint8_t* copies, Geometry& g, uint32_t* extended_at, uint32_t* extended_bytes) {
    usr::Vec<uint8_t> page;
    *extended_at = *extended_bytes = 0;
    if (!pick_copy(copies, kOnfiBytes, page) || __builtin_memcmp(page.data(), "ONFI", 4) != 0) return false;
    const uint8_t* p = page.data();
    const uint32_t features = abi::rd_le16(p + 6);
    if (features & 1u) return false; // 16-bit bus
    copy_organization(g, p);
    if (p[112] != 0xFFu) {
        g.need_strength = p[112];
        g.need_step = 512u;
    } else if (features & (1u << 7)) {
        *extended_at = kOnfiBytes * p[14];
        *extended_bytes = abi::rd_le16(p + 12) * 16u;
    }
    // Micron puts the number of read retry modes into the bytes for the maker, nand_micron.c:36-55,84-88
    const bool set_features = abi::rd_le16(p + 8) & (1u << 2);
    if (g.id[0] == kMicron && set_features && p[180]) g.read_modes = p[180];
    return true;
}

// nand_onfi.c:35-133: a CRC, "EPPS", eight sections by type and length, then their contents
bool decode_onfi_extended(const uint8_t* page, uint32_t bytes, Geometry& g) {
    constexpr uint32_t kSections = 8u, kHeader = 32u, kEccSection = 2u;
    if (bytes < kHeader || crc16(page + 2, bytes - 2u) != abi::rd_le16(page) || __builtin_memcmp(page + 2, "EPPS", 4) != 0) return false;
    for (uint32_t i = 0, at = kHeader; i < kSections; ++i) {
        const uint32_t type = page[16u + i * 2u], len = page[17u + i * 2u] * 16u;
        if (len > bytes - at) return false;
        if (type == kEccSection) {
            if (len < 8u || !page[at + 1u] || page[at + 1u] > 14u) return false;
            g.need_strength = page[at];
            g.need_step = 1u << page[at + 1u];
            return true;
        }
        at += len;
    }
    return false;
}

// Offsets of struct nand_jedec_params, Linux include/linux/mtd/jedec.h:28-100
bool decode_jedec(const uint8_t* copies, Geometry& g) {
    usr::Vec<uint8_t> page;
    if (!pick_copy(copies, kJedecBytes, page) || __builtin_memcmp(page.data(), "JESD", 4) != 0) return false;
    const uint8_t* p = page.data();
    if (abi::rd_le16(p + 6) & 1u) return false;
    copy_organization(g, p);
    if (p[212] >= 9u && p[212] <= 14u) {
        g.need_strength = p[211];
        g.need_step = 1u << p[212];
    }
    return true;
}

bool decode_id(Geometry& g, bool jedec_id) {
    g.bits_per_cell = (g.id[2] >> 2 & 3u) + 1u;
    for (const Listed& l : kListed) {
        if (__builtin_memcmp(g.id, l.id, l.id_len) != 0) continue;
        __builtin_memcpy(g.model, l.model, sizeof(g.model));
        g.page_bytes = l.page;
        g.oob_bytes = l.oob;
        g.pages_per_block = l.block_kib * 1024u / l.page;
        g.blocks = l.mib * 1024u / l.block_kib;
        g.need_strength = l.strength;
        g.need_step = l.step;
        g.scrambling = l.scrambling;
        return true;
    }
    uint32_t mib = 0, block = 0;
    for (const Capacity& c : kCapacities) if (c.id == g.id[1]) mib = c.mib;
    const bool mlc = g.bits_per_cell > 1u;
    if (!mib || g.id_len < 4u) return false;
    if (g.id[0] == kSamsung && mlc && g.id_len == 6u && g.id[5]) {
        if (!decode_samsung_mlc(g, &block)) return false;
    } else if (g.id[0] == kHynix && mlc && g.id_len >= 6u) {
        if (!decode_hynix_mlc(g, jedec_id, &block)) return false;
    } else if (!decode_common(g, &block)) {
        return false;
    }
    g.pages_per_block = block / g.page_bytes;
    g.blocks = static_cast<uint32_t>((uint64_t{mib} << 20) / block);
    return true;
}

// Pages with the marker: nand_micron.c:509-512, nand_samsung.c:125-128, nand_hynix.c:700-703, nand_toshiba.c:300
void decode_maker(Geometry& g) {
    const bool mlc = g.bits_per_cell > 1u, korean = g.id[0] == kSamsung || g.id[0] == kHynix;
    if (korean && mlc) {
        g.mark_first = false;
        g.mark_last = true;
    } else if (korean || (g.id[0] == kToshiba && !mlc) || (g.id[0] == kMicron && g.page_bytes == 2048u)) {
        g.mark_second = true;
    } else if (!mlc && g.id[0] != kToshiba && g.id[0] != kMicron) {
        g.mark_second = g.mark_last = true; // Winbond marks the first or the second page, Spansion one of these or the last
    }
    if (g.id[0] == kHynix && g.bits_per_cell > 2u) g.scrambling = true;
    if (__builtin_memcmp(g.model, "TC58TEG5DCLTA00", 15) == 0 || __builtin_memcmp(g.model, "H27UCG8T2ETR-BC", 15) == 0) g.scrambling = true;
}

} // namespace blk::nand
