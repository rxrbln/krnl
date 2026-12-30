// What a SPI NOR flash is: its own parameters (SFDP, JEDEC JESD216B), or a table by ID for chips without them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "common/vec.h"
#include "nor/nor.h"

namespace blk::nor {
namespace {

constexpr uint32_t kSmallest = 1u << 16; // chip

struct Known {
    uint8_t id[kIdBytes], id_bytes;
    uint8_t size_log2;
    uint8_t erase; // sizes, the bits below
    bool    pages;
};

constexpr uint8_t k4K = 1u, k32K = 2u, k64K = 4u, k256K = 8u;
constexpr EraseType kErase[] = {{4096, 0x20}, {32768, 0x52}, {65536, 0xD8}, {262144, 0xD8}};

// From the datasheets. The third byte is a size with some makers only, so there is no guess for others.
constexpr Known kKnown[] = {
    {{0x01, 0x02, 0x15, 0x4D}, 4, 22, k64K, true},         // Spansion S25FL032P: 4 KB only at one end
    {{0x01, 0x02, 0x16, 0x4D}, 4, 23, k64K, true},         // S25FL064P
    {{0x01, 0x20, 0x18, 0x03, 0x00}, 5, 24, k256K, true},  // S25FL128P, two kinds
    {{0x01, 0x20, 0x18, 0x03, 0x01}, 5, 24, k64K, true},
    {{0x1F, 0x48, 0x00}, 3, 23, k4K | k32K | k64K, false}, // Atmel AT25DF641: each sector is protected at power-up
    {{0x1F, 0x86, 0x01}, 3, 21, k4K | k32K | k64K, true},  // Adesto AT25SF161
    {{0x1F, 0x87, 0x01}, 3, 22, k4K | k32K | k64K, true},  // AT25SF321
    {{0x20, 0x20, 0x12}, 3, 18, k64K, true},               // ST M25P20
    {{0x20, 0x20, 0x13}, 3, 19, k64K, true},               // M25P40
    {{0x20, 0x20, 0x15}, 3, 21, k64K, true},               // M25P16
    {{0x20, 0x20, 0x17}, 3, 23, k64K, true},               // M25P64
    {{0x89, 0x89, 0x11}, 3, 21, k64K, true},               // Numonyx S33, small blocks at the bottom
    {{0x89, 0x89, 0x12}, 3, 22, k64K, true},
    {{0x89, 0x89, 0x13}, 3, 23, k64K, true},
    {{0x89, 0x89, 0x15}, 3, 21, k64K, true},               // and at the top
    {{0x89, 0x89, 0x16}, 3, 22, k64K, true},
    {{0x89, 0x89, 0x17}, 3, 23, k64K, true},
    {{0xBF, 0x25, 0x41}, 3, 21, k4K | k32K | k64K, false}, // SST SST25VF016B
    {{0xBF, 0x25, 0x4A}, 3, 22, k4K | k32K | k64K, false}, // SST25VF032B
    {{0xC2, 0x20, 0x15}, 3, 21, k4K | k64K, true},         // Macronix MX25L1606E; 52h erases 64 KB here, 32 KB in others of this ID
    {{0xC2, 0x20, 0x16}, 3, 22, k4K | k64K, true},         // MX25L3206E
    {{0xC2, 0x20, 0x17}, 3, 23, k4K | k64K, true},         // MX25L6406E
};

constexpr uint32_t kSignature = 0x50444653u; // "SFDP"
constexpr uint8_t  kReadSfdp = 0x5Au;
constexpr uint32_t kWords = 9u; // of the basic table, in all revisions
constexpr uint16_t kSectorMap = 0xFF81u;

struct Table {
    Bus& bus;
    usr::Vec<uint8_t> data;

    bool read(uint32_t at, uint32_t bytes) {
        const uint8_t command[] = {kReadSfdp, static_cast<uint8_t>(at >> 16), static_cast<uint8_t>(at >> 8), static_cast<uint8_t>(at), 0};
        return at + bytes <= kMaxBytes && data.resize(bytes) && bus.transfer(command, sizeof(command), data.data(), bytes);
    }
    uint32_t words() const { return static_cast<uint32_t>(data.size() / 4u); }
    uint32_t word(uint32_t n) const { return abi::rd_le32(data.data() + n * 4u); } // from 0 on, in the standard from 1
};

// Where a table lies and its words, by a parameter header
struct Header {
    uint16_t id;
    uint8_t  major, words;
    uint32_t at;
    explicit Header(const uint8_t* p)
        : id(static_cast<uint16_t>(p[7] << 8 | p[0])), major(p[2]), words(p[3]), at(abi::rd_le32(p + 4) & 0xFFFFFFu) {}
};

// The erase types (a bit each) that work in every region of every layout that a chip of so many bytes can have
uint32_t uniform_types(const Table& map, uint64_t bytes) {
    uint32_t types = 0xFu;
    for (uint32_t i = 0; i < map.words();) {
        const uint32_t w = map.word(i), regions = (w >> 16 & 0xFFu) + 1u;
        if (!(w & 2u)) { // how to find out which layout it has
            i += 2u;
            continue;
        }
        if (regions >= map.words() - i) return 0;
        uint64_t sum = 0;
        for (uint32_t r = 1; r <= regions; ++r) {
            types &= map.word(i + r);
            sum += (uint64_t{map.word(i + r) >> 8} + 1u) * 256u;
        }
        if (sum != bytes) return 0;
        if (w & 1u) return types;
        i += regions + 1u;
    }
    return 0;
}

} // namespace

bool Geometry::add_erase(EraseType e) {
    uint32_t at = erase_types;
    for (uint32_t i = 0; i < erase_types; ++i) if (erase[i].bytes == e.bytes || erase[i].opcode == e.opcode) return false;
    for (; at && erase[at - 1u].bytes > e.bytes; --at) erase[at] = erase[at - 1u];
    erase[at] = e;
    ++erase_types;
    return true;
}

bool find_known(const uint8_t (&id)[kIdBytes], Geometry& g) {
    for (const Known& k : kKnown) {
        if (__builtin_memcmp(id, k.id, k.id_bytes) != 0) continue;
        g = {};
        g.bytes = 1u << k.size_log2, g.pages = k.pages;
        for (uint32_t i = 0; i < 4u; ++i) if (k.erase >> i & 1u) (void)g.add_erase(kErase[i]);
        return true;
    }
    return false;
}

bool read_sfdp(Bus& bus, Geometry& g) {
    Table t{bus, {}}, other{bus, {}};
    if (!t.read(0, 16) || t.word(0) != kSignature || t.data[5] != 1u) return false;
    const uint32_t headers = t.data[6];
    const Header basic(t.data.data() + 8);
    const uint32_t basic_words = basic.words >= 11u ? 11u : kWords;
    if ((basic.id & 0xFFu) != 0u || basic.major != 1u || basic.words < kWords || !t.read(basic.at, basic_words * 4u)) return false;

    // The size in bits: less one, or as a power of two
    const uint32_t first = t.word(0), density = t.word(1), log2 = density & 0x7FFFFFFFu;
    if (!(density >> 31) && (density & 7u) != 7u) return false;
    const uint64_t bytes = (density >> 31 ? log2 < 32u ? uint64_t{1} << log2 : 0u : uint64_t{density} + 1u) / 8u;
    if (bytes < kSmallest || bytes > kMaxBytes || (bytes & (bytes - 1u)) || (first >> 17 & 3u) == 2u) return false; // 2: addresses of four bytes only
    const bool page_256 = basic_words < 11u || (1u << ((t.word(10) >> 4) & 0xFu)) >= kPageBytes;
    g = {};
    g.bytes = static_cast<uint32_t>(bytes), g.pages = (first & 4u) != 0 && page_256, g.sfdp = true;

    uint32_t types = 0xFu;
    for (uint32_t i = 1; i <= headers; ++i) {
        if (!other.read(8u + i * 8u, 8)) {
            types = 0;
            break;
        }
        const Header h(other.data.data());
        if (h.id == kSectorMap) types &= h.major == 1u && other.read(h.at, h.words * 4u) ? uniform_types(other, bytes) : 0u;
    }

    // With one that makes no sense none of them counts; the opcode for 4 KB is there twice
    bool sane = true, small = (first & 3u) != 1u;
    for (uint32_t i = 0; i < 4u; ++i) {
        const uint8_t size = t.data[28u + i * 2u], opcode = t.data[29u + i * 2u];
        if (!size) continue;
        const bool known = opcode == 0x20u || opcode == 0x52u || opcode == 0xD7u || opcode == 0xD8u; // never the one for the whole chip
        if (!known || size < 12u || size > 18u || uint64_t{1} << size >= bytes) sane = false;
        else if (types >> i & 1u) sane &= g.add_erase({1u << size, opcode});
        small |= size == 12u && opcode == t.data[1];
    }
    if (!sane || !small) g.erase_types = 0;
    return true;
}

} // namespace blk::nor
