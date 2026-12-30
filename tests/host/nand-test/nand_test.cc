// Host test of the NAND layer, the JZ4780 NAND controller code and the read-only disk against models of the hardware
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <random>

#include "blk-srv/partitions.h"
#include "drivers/ingenic-nand/ingenic_nand.h"
#include "model.h"
#include "nand/nand_disk.h"

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void  free(void* p) { std::free(p); }
void* realloc(void* p, size_t n) { return std::realloc(p, n); }
void  init_heap(abi::IoRing*) {}
} // namespace usr

namespace {

using namespace blk;
using Bytes = std::vector<uint8_t>;

unsigned g_checks = 0, g_failed = 0;
void expect(bool ok, const char* what, int line) {
    ++g_checks;
    if (ok) return;
    ++g_failed;
    printf("FAILED line %d: %s\n", line, what);
}
#define EXPECT(x) expect((x), #x, __LINE__)

std::mt19937 g_random(20261225);
uint32_t below(uint32_t n) { return g_random() % n; }
Bytes noise(size_t n) {
    Bytes b(n);
    for (auto& v : b) v = static_cast<uint8_t>(g_random());
    return b;
}
std::vector<uint32_t> distinct(uint32_t count, uint32_t range) {
    std::map<uint32_t, bool> s;
    while (s.size() < count) s[below(range)] = true;
    std::vector<uint32_t> v;
    for (const auto& e : s) v.push_back(e.first);
    return v;
}

abi::IoRing g_ring{};
std::string g_log;

// --- The chip of the CI20 and what other software writes to it ---

void put16(uint8_t* p, uint32_t v) { p[0] = static_cast<uint8_t>(v), p[1] = static_cast<uint8_t>(v >> 8); }
void put32(uint8_t* p, uint32_t v) { put16(p, v), put16(p + 2, v >> 16); }
uint32_t crc16(const uint8_t* p, size_t n) {
    uint32_t crc = 0x4F4E;
    for (size_t i = 0; i < n * 8u; ++i) {
        const uint32_t top = (crc >> 15 & 1u) ^ (p[i / 8u] >> (7u - i % 8u) & 1u);
        crc = (crc << 1 & 0xFFFFu) ^ (top ? 0x8005u : 0u);
    }
    return crc;
}
Bytes thrice(const Bytes& p) {
    Bytes all;
    for (int i = 0; i < 3; ++i) all.insert(all.end(), p.begin(), p.end());
    return all;
}
Bytes onfi_page(const model::Chip& c, uint8_t ecc, uint8_t modes) {
    Bytes p(256);
    memcpy(p.data(), "ONFI", 4);
    put16(&p[4], 0x7E), put16(&p[6], 0x40 | (ecc == 0xFF ? 0x80 : 0)), put16(&p[8], 0x3F);
    put16(&p[12], 3), p[14] = 3;
    memcpy(&p[32], "MICRON      MT29F64G08CBABAWP   ", 32);
    p[64] = 0x2C;
    put32(&p[80], c.page_bytes), put16(&p[84], c.oob_bytes), put32(&p[92], c.pages_per_block), put32(&p[96], c.blocks);
    p[100] = 1, p[101] = 0x23, p[102] = 2, p[112] = ecc, p[166 + 14] = modes;
    put16(&p[254], crc16(p.data(), 254));
    return p;
}
void make_micron(model::Chip& c, uint8_t ecc = 12, uint8_t modes = 8) { // 12 bits per 512 bytes: what the engine corrects
    c.id = {0x2C, 0x64, 0x44, 0x4B, 0xA9, 0x00, 0x00, 0x00};
    c.onfi_id = {'O', 'N', 'F', 'I'};
    c.parameters = thrice(onfi_page(c, ecc, modes));
}

// As Linux and U-Boot write a page with ECC
void write_page(model::Chip& c, uint32_t page, const Bytes& data, const std::function<void(uint8_t*)>& oob = nullptr) {
    auto& p = c.page(page);
    std::copy(data.begin(), data.end(), p.begin());
    if (oob) oob(&p[c.page_bytes]);
    const uint32_t steps = c.page_bytes / 1024u;
    for (uint32_t i = 0; i < steps; ++i) model::Board::code(24, 1024).encode(&p[i * 1024u], &p[c.page_bytes + c.oob_bytes - steps * 42u + i * 42u]);
}
void flip_in_step(model::Chip& c, uint32_t page, uint32_t step, uint32_t count, uint32_t good_mode = 0) {
    const uint32_t ecc = c.page_bytes + c.oob_bytes - c.page_bytes / 1024u * 42u + step * 42u;
    for (const uint32_t b : distinct(count, 1066u * 8u))
        c.flips[page].push_back({b < 8192u ? step * 8192u + b : ecc * 8u + b - 8192u, good_mode});
}

using Bad = std::map<uint32_t, uint8_t>; // blocks with the two bits that a table stores for them
constexpr uint8_t kFactory = 0, kWorn = 2;

void write_table(model::Chip& c, uint32_t block, bool mirror, bool uboot, uint8_t version, const Bad& bad) {
    Bytes data(c.page_bytes, 0xFF);
    const char* sign = mirror ? "1tbB" : "Bbt0";
    const uint32_t at = uboot ? 0 : 5;
    if (!uboot) memcpy(data.data(), sign, 4), data[4] = version;
    for (const auto& [b, bits] : bad) data[at + b / 4u] = static_cast<uint8_t>((data[at + b / 4u] & ~(3u << (b % 4u * 2u))) | bits << (b % 4u * 2u));
    write_page(c, block * c.pages_per_block, data, [&](uint8_t* oob) { if (uboot) memcpy(oob + 8, sign, 4), oob[12] = version; });
}
Bad parse_table(model::Chip& c, uint32_t block, bool uboot, uint8_t* version) {
    const auto& p = c.page(block * c.pages_per_block);
    *version = uboot ? p[c.page_bytes + 12] : p[4];
    Bad bad;
    for (uint32_t b = 0; b < c.blocks; ++b)
        if (const uint8_t bits = p[(uboot ? 0 : 5) + b / 4u] >> (b % 4u * 2u) & 3u; bits != 3) bad[b] = bits;
    return bad;
}
void mark_factory(model::Chip& c, uint32_t block) { c.page(block * c.pages_per_block)[c.page_bytes] = 0; }

// Like U-Boot cmd_writespl.c: two pairs of a scrambled page and one with its scrambled ECC, nothing in the OOB
void write_spl(model::Chip& c, uint32_t copy) {
    for (uint32_t p = 0; p < 4; ++p) {
        const Bytes data = noise(c.page_bytes);
        std::copy(data.begin(), data.end(), c.page(copy * 128u + p).begin());
    }
}

// The driver on a board
struct Rig {
    model::Board board;
    ingenic::Controller<model::Board> controller{board};
    std::unique_ptr<nand::Chip> chip;
    nand::Disk disk;

    bool probe() {
        board.chip.dead = false, board.chip.cut = -1;
        board.chip.command(0xFF); // a boot loader was there before
        board.chip.now += 10000000;
        chip = std::make_unique<nand::Chip>(controller);
        if (!chip->identify()) return false;
        const nand::Geometry& g = chip->geometry();
        if (!chip->start(ingenic::kCode, ingenic::kBootBytes / g.block_bytes(), ingenic::layout_certain(g))) return false;
        disk.init(*chip, "test-nand");
        g_log.clear();
        disk.describe(g_ring);
        return true;
    }
    bool sectors(uint64_t at, Bytes& out) {
        return disk.read_sector(&disk, g_ring, at, reinterpret_cast<char*>(out.data()), out.size());
    }
    int32_t request(uint32_t op, uint32_t first, uint32_t count = 1, Bytes data = {}, uint32_t magic = abi::kNandRequestMagic) {
        const abi::NandRequest req{magic, op, first, count};
        uint64_t lo = 0, n = 0;
        const int32_t r = disk.flash->check(&disk, req, static_cast<uint32_t>(data.size()), &lo, &n);
        if (r != 0) return r;
        const int32_t w = disk.flash->change(&disk, g_ring, req, reinterpret_cast<const char*>(data.data()));
        EXPECT(!board.chip.wp_high);
        return w;
    }
    bool clean() {
        if (!board.faults().empty()) printf("model: %s\n", board.faults().c_str());
        return board.faults().empty();
    }
    bool untouched() const { return !board.chip.programs && !board.chip.erases && !board.chip.refused && !board.wp_released; }
};

// --- Tests ---

void test_bch() {
    for (const auto& [t, n] : {std::pair{24u, 1024u}, std::pair{4u, 512u}}) {
        const bch::Engine& e = model::Board::code(t, n);
        const bch::Reference r(t, n);
        EXPECT(e.full() && e.parity_bytes() == t * 14u / 8u);
        for (uint32_t round = 0; round < 24; ++round) {
            Bytes word = noise(n);
            word.resize(n + e.parity_bytes());
            e.encode(word.data(), &word[n]);
            EXPECT(r.valid(word.data(), &word[n]));
            const uint32_t errors = round < 3 ? t - round : below(t + 1);
            const auto at = distinct(errors, static_cast<uint32_t>(word.size()) * 8u);
            for (const uint32_t b : at) word[b / 8u] ^= static_cast<uint8_t>(1u << (b % 8u));
            std::vector<uint32_t> a, b;
            EXPECT(e.decode(word.data(), &word[n], a) && a == at);
            EXPECT(r.decode(word.data(), &word[n], b) && b == at);
        }
        for (uint32_t extra = 1; extra < 12; ++extra) { // past the limit both have to refuse, or to agree on another word
            Bytes word = noise(n);
            word.resize(n + e.parity_bytes());
            e.encode(word.data(), &word[n]);
            for (const uint32_t b : distinct(t + extra, static_cast<uint32_t>(word.size()) * 8u)) word[b / 8u] ^= static_cast<uint8_t>(1u << (b % 8u));
            std::vector<uint32_t> a, b;
            const bool ok = e.decode(word.data(), &word[n], a);
            EXPECT(ok == r.decode(word.data(), &word[n], b) && (!ok || a == b));
        }
    }
}

void test_identify() {
    const auto geometry = [](const std::function<void(model::Chip&)>& setup) {
        Rig r;
        setup(r.board.chip);
        nand::Chip c(r.controller);
        const bool ok = c.identify();
        EXPECT(r.clean() && r.untouched());
        return ok ? c.geometry() : nand::Geometry{};
    };
    const auto is = [](const nand::Geometry& g, uint32_t page, uint32_t oob, uint32_t pages, uint32_t blocks) {
        return g.page_bytes == page && g.oob_bytes == oob && g.pages_per_block == pages && g.blocks == blocks;
    };
    nand::Geometry g = geometry([](model::Chip& c) { make_micron(c, 24); });
    EXPECT(is(g, 8192, 448, 256, 4096) && g.need_strength == 24 && g.need_step == 512 && g.read_modes == 8 && g.bits_per_cell == 2);
    EXPECT(!strcmp(g.model, "MT29F64G08CBABAWP") && g.mark_first && !g.mark_second && !g.mark_last && g.id_len == 5);
    // first copy damaged; then each copy in another place, which only the majority repairs; then all alike
    EXPECT(is(geometry([](model::Chip& c) { make_micron(c), c.parameters[81] ^= 0xFF; }), 8192, 448, 256, 4096));
    EXPECT(is(geometry([](model::Chip& c) { make_micron(c); for (int i = 0; i < 3; ++i) c.parameters[i * 256 + 80 + i] ^= 0x55; }), 8192, 448, 256, 4096));
    EXPECT(is(geometry([](model::Chip& c) { make_micron(c); for (int i = 0; i < 3; ++i) c.parameters[i * 256 + 81] ^= 0x55; }), 0, 0, 0, 0));
    // extended page: 40 bit per 1024 bytes
    g = geometry([](model::Chip& c) {
        make_micron(c, 0xFF);
        Bytes e(48);
        memcpy(&e[2], "EPPS", 4);
        e[16] = 2, e[17] = 1, e[32] = 40, e[33] = 10;
        put16(e.data(), crc16(&e[2], 46));
        c.parameters.insert(c.parameters.end(), e.begin(), e.end());
    });
    EXPECT(g.need_strength == 40 && g.need_step == 1024);
    g = geometry([](model::Chip& c) {
        c.id = {0x98, 0xDE, 0x94, 0x93, 0x76, 0x51, 0, 0};
        c.jedec_id = {'J', 'E', 'D', 'E', 'C'};
        Bytes p(512);
        memcpy(p.data(), "JESD", 4);
        put32(&p[80], 16384), put16(&p[84], 1280), put32(&p[92], 256), put32(&p[96], 2048);
        p[100] = 1, p[102] = 2, p[211] = 40, p[212] = 10;
        put16(&p[510], crc16(p.data(), 510));
        c.jedec_parameters = thrice(p);
    });
    EXPECT(is(g, 16384, 1280, 256, 2048) && g.need_strength == 40);
    // by the ID bytes: K9GAG08U0E, H27UBG8T2A, TC58NVG6D2 of the list, K9F2G08U0C with small blocks
    g = geometry([](model::Chip& c) { c.id = {0xEC, 0xD5, 0x84, 0x72, 0x50, 0x42, 0xEC, 0xD5}; });
    EXPECT(is(g, 8192, 436, 128, 2048) && g.need_strength == 24 && g.need_step == 1024 && g.mark_last && !g.mark_first);
    g = geometry([](model::Chip& c) { c.id = {0xAD, 0xD7, 0x94, 0x9A, 0x74, 0x42, 0xAD, 0xD7}; });
    EXPECT(is(g, 8192, 448, 256, 2048) && g.mark_last && !g.scrambling);
    g = geometry([](model::Chip& c) { c.id = {0x98, 0xDE, 0x94, 0x82, 0x76, 0x56, 0x04, 0x20}; });
    EXPECT(is(g, 8192, 640, 256, 4096) && !strcmp(g.model, "TC58NVG6D2"));
    g = geometry([](model::Chip& c) { c.id = {0xEC, 0xDA, 0x10, 0x95, 0x44, 0xEC, 0xDA, 0x10}; });
    EXPECT(is(g, 2048, 64, 64, 2048) && g.mark_second && g.bits_per_cell == 1 && g.id_len == 5);
    g = geometry([](model::Chip& c) { c.id = {0xAD, 0xDE, 0x94, 0xDA, 0x74, 0xC4, 0, 0}; });
    EXPECT(is(g, 8192, 640, 256, 4096) && g.scrambling);
    // the page of the factory's marker: Winbond's first or second, Spansion's one of these or the last
    for (const uint8_t maker : {0xEF, 0x01}) {
        for (const uint32_t page : {0u, 1u, 63u}) {
            Rig r;
            model::Chip& c = r.board.chip;
            c.page_bytes = 2048, c.oob_bytes = 64, c.pages_per_block = 64, c.blocks = 1024;
            c.id = {maker, 0xF1, 0x00, 0x95, 0x00, 0, 0, 0};
            c.page(300 * 64 + page)[2048] = 0;
            nand::Chip chip(r.controller);
            EXPECT(chip.identify() && is(chip.geometry(), 2048, 64, 64, 1024));
            EXPECT(chip.start(nand::EccCode{512, 4, 7}, 0, true) && chip.writable() && chip.bad(300) && chip.bad_blocks() == 1);
            EXPECT(chip.erase(300) == abi::kErrPerm && r.clean() && !c.erases);
        }
    }
    // a code is good for what the maker asks for, or the chip can only be read: errors per byte, and those in one place
    const auto writable = [](uint8_t need, nand::EccCode code) {
        Rig r;
        make_micron(r.board.chip, need);
        nand::Chip chip(r.controller);
        EXPECT(chip.identify() && chip.start(code, 0, true) && (chip.writable() || chip.erase(200) == abi::kErrPerm) && r.clean() && r.untouched());
        return chip.writable();
    };
    EXPECT(writable(12, ingenic::kCode) && !writable(13, ingenic::kCode) && !writable(40, ingenic::kCode));
    EXPECT(writable(4, {512, 4, 7}) && writable(1, {512, 4, 7}) && !writable(8, {512, 4, 7}) && !writable(5, {512, 4, 7}));
    EXPECT(!writable(0, {512, 4, 7})); // MLC that does not say
    // nothing there, and one that never gets ready
    EXPECT(!geometry([](model::Chip& c) { c.dead = true; }).page_bytes);
    EXPECT(!geometry([](model::Chip& c) { make_micron(c), c.stuck = true; }).page_bytes);
}

void test_read() {
    Rig r;
    model::Chip& c = r.board.chip;
    make_micron(c, 12, 1);
    write_table(c, 4095, false, false, 1, {});
    const uint32_t first = 38u * 256u; // start of "system"
    std::vector<Bytes> data;
    for (uint32_t i = 0; i < 6; ++i) data.push_back(noise(8192)), write_page(c, first + i, data[i]);
    EXPECT(r.probe());
    Bytes got(8192), sector(512);
    EXPECT(r.sectors(first * 16u, got) && got == data[0]);
    for (uint32_t s = 0; s < 8; ++s) flip_in_step(c, first + 1, s, s * 3u + 3u); // 3 to 24, the limit
    EXPECT(r.sectors((first + 1) * 16u, got) && got == data[1]);
    abi::NandInfo info;
    EXPECT(r.disk.flash->read(&r.disk, g_ring, abi::kNandInfoAt, reinterpret_cast<char*>(&info), sizeof(info)) == sizeof(info));
    EXPECT(info.corrected_bits == 108 && !info.failed_sectors && info.ecc_offset == 112 && info.boot_blocks == 4 && info.flags == 3);
    // one step past the limit: its two sectors fail and the others do not
    flip_in_step(c, first + 2, 5, 25);
    EXPECT(!r.sectors((first + 2) * 16u, got));
    for (uint32_t s = 0; s < 16; ++s) {
        const bool ok = r.sectors((first + 2) * 16u + s, sector);
        EXPECT(ok == (s / 2 != 5) && (!ok || std::equal(sector.begin(), sector.end(), &data[2][s * 512u])));
    }
    // across pages, and a part of a sector
    Bytes part(1000);
    EXPECT(r.sectors((first + 3) * 16u + 15u, part));
    EXPECT(std::equal(part.begin(), part.begin() + 512, &data[3][7680]) && std::equal(part.begin() + 512, part.end(), data[4].begin()));
    // erased pages, with as many wrong bits as the ECC takes and with more
    const Bytes erased(8192, 0xFF);
    EXPECT(r.sectors((first + 10) * 16u, got) && got == erased);
    flip_in_step(c, first + 11, 2, 24);
    EXPECT(r.sectors((first + 11) * 16u, got) && got == erased);
    flip_in_step(c, first + 12, 2, 40);
    EXPECT(!r.sectors((first + 12) * 16u, got) && r.sectors((first + 12) * 16u, sector));
    EXPECT(!r.sectors(r.disk.sectors, sector));
    // raw pages are as stored
    Bytes raw(2 * 8640);
    const uint64_t raw_at = abi::kNandRawAt + uint64_t{first} * 8640u;
    EXPECT(r.disk.flash->read(&r.disk, g_ring, raw_at, reinterpret_cast<char*>(raw.data()), 17280) == 17280);
    EXPECT(std::equal(raw.begin(), raw.begin() + 8640, c.page(first).begin()));
    EXPECT(r.disk.flash->read(&r.disk, g_ring, raw_at + 1, reinterpret_cast<char*>(raw.data()), 8640) == abi::kErrInval);
    EXPECT(r.disk.flash->read(&r.disk, g_ring, abi::kNandRawAt + uint64_t{4096u * 256u} * 8640u, reinterpret_cast<char*>(raw.data()), 8640) == 0);
    // the engine and the chip stop to answer
    r.board.bch_stuck = true;
    EXPECT(!r.sectors((first + 5) * 16u, got));
    r.board.bch_stuck = false;
    EXPECT(r.sectors((first + 5) * 16u, got) && got == data[5]);
    EXPECT(r.clean());
    c.stuck = true;
    EXPECT(!r.sectors(first * 16u, got) && r.untouched());
}

void test_read_retry() {
    Rig r;
    model::Chip& c = r.board.chip;
    make_micron(c, 12, 8);
    write_table(c, 4095, false, false, 1, {});
    const Bytes data = noise(8192);
    write_page(c, 20000, data);
    flip_in_step(c, 20000, 1, 60, 3), flip_in_step(c, 20000, 6, 60, 5); // each good in another mode
    write_page(c, 20001, data);
    flip_in_step(c, 20001, 0, 60);
    EXPECT(r.probe());
    Bytes got(8192);
    EXPECT(r.sectors(20000 * 16u, got) && got == data && c.mode == 0);
    EXPECT(!r.sectors(20001 * 16u, got) && c.mode == 0);
    const uint32_t reads = c.reads;
    EXPECT(!r.sectors(20001 * 16u, got) && c.reads == reads); // a failure is not asked for again and again
    EXPECT(r.clean() && r.untouched());
}

void test_tables() {
    const Bad linux_bad{{100, kFactory}, {2000, kWorn}, {4093, kFactory}}, uboot_bad{{100, kFactory}, {3000, kWorn}};
    const auto bad_of = [](const std::function<void(model::Chip&)>& setup) {
        Rig r;
        make_micron(r.board.chip);
        mark_factory(r.board.chip, 777); // a marker that no table knows
        setup(r.board.chip);
        std::vector<uint32_t> bad;
        EXPECT(r.probe());
        for (uint32_t b = 0; b < 4096; ++b) if (r.chip->bad(b)) bad.push_back(b);
        EXPECT(r.chip->state(4095) & abi::kNandReserved && r.chip->state(4092) & abi::kNandReserved && !(r.chip->state(4091) & abi::kNandReserved));
        EXPECT(r.clean() && r.untouched());
        return bad;
    };
    using List = std::vector<uint32_t>;
    EXPECT(bad_of([&](model::Chip&) {}) == List({777})); // no table: from the markers, and none is made
    EXPECT(bad_of([&](model::Chip& c) { write_table(c, 4095, false, false, 1, linux_bad); }) == List({100, 2000, 4093}));
    EXPECT(bad_of([&](model::Chip& c) { write_table(c, 4094, false, true, 1, uboot_bad); }) == List({100, 3000}));
    // the newer one of a pair, also past the end of the count
    EXPECT(bad_of([&](model::Chip& c) { write_table(c, 4095, false, false, 1, {}), write_table(c, 4094, true, false, 2, linux_bad); }) == List({100, 2000, 4093}));
    EXPECT(bad_of([&](model::Chip& c) { write_table(c, 4095, false, false, 0, linux_bad), write_table(c, 4094, true, false, 255, {}); }) == List({100, 2000, 4093}));
    EXPECT(bad_of([&](model::Chip& c) { write_table(c, 4095, false, false, 255, {}), write_table(c, 4094, true, false, 0, linux_bad); }) == List({100, 2000, 4093}));
    // the newer one cannot be read
    EXPECT(bad_of([&](model::Chip& c) {
        write_table(c, 4095, false, false, 9, {}), write_table(c, 4094, true, false, 8, linux_bad);
        flip_in_step(c, 4095 * 256, 1, 50);
    }) == List({100, 2000, 4093}));
    // a table block that is marked bad is passed over
    EXPECT(bad_of([&](model::Chip& c) {
        write_table(c, 4095, false, false, 9, {}), write_table(c, 4094, false, false, 8, linux_bad);
        mark_factory(c, 4095);
    }) == List({100, 2000, 4093}));
    // those of Linux and U-Boot together
    EXPECT(bad_of([&](model::Chip& c) { write_table(c, 4095, false, false, 1, linux_bad), write_table(c, 4093, false, true, 1, uboot_bad); }) == List({100, 2000, 3000, 4093}));
    EXPECT(g_log.find("which differ") != std::string::npos);

    Rig r;
    make_micron(r.board.chip);
    write_page(r.board.chip, 100 * 256, noise(8192));
    write_table(r.board.chip, 4095, false, false, 1, linux_bad);
    EXPECT(r.probe());
    Bytes sector(512);
    EXPECT(!r.sectors(100 * 4096u, sector) && r.sectors(101 * 4096u, sector)); // fails and is not skipped
    char states[4096];
    EXPECT(r.disk.flash->read(&r.disk, g_ring, abi::kNandStateAt + 96, states, 4096) == 4000 && states[4] == abi::kNandFactoryBad && states[1904] == abi::kNandWorn);
}

void test_spl() {
    Rig r;
    model::Chip& c = r.board.chip;
    make_micron(c);
    write_table(c, 4095, false, false, 1, {});
    for (uint32_t i = 0; i < 8; ++i) write_spl(c, i);
    const Bytes data = noise(8192);
    write_page(c, 1024, data);
    EXPECT(r.probe());
    Bytes got(8192), sector(512), raw(8640);
    for (uint32_t i = 0; i < 8; ++i) {
        for (uint32_t p = 0; p < 4; ++p) EXPECT(!r.sectors((i * 128u + p) * 16u, sector)); // never wrong data
        EXPECT(r.sectors((i * 128u + 4u) * 16u, got) && got == Bytes(8192, 0xFF));
        EXPECT(r.disk.flash->read(&r.disk, g_ring, abi::kNandRawAt + uint64_t{i * 128u} * 8640u, reinterpret_cast<char*>(raw.data()), 8640) == 8640);
        EXPECT(raw == c.page(i * 128u));
    }
    EXPECT(r.sectors(1024u * 16u, got) && got == data); // the first one behind
    EXPECT(r.clean() && r.untouched());
}

void test_change() {
    Rig r;
    model::Chip& c = r.board.chip;
    make_micron(c);
    const Bad bad{{100, kFactory}, {2000, kWorn}};
    write_table(c, 4095, false, false, 1, bad);
    EXPECT(r.probe());
    const uint32_t block = 200, page = block * 256;
    for (uint32_t i = 0; i < 3; ++i) write_page(c, page + i, noise(8192));
    const auto before = c.array;

    // refused, and nothing is sent to the chip
    const Bytes data = noise(8192);
    for (uint32_t b : {0u, 3u, 100u, 2000u, 4092u, 4095u}) {
        EXPECT(r.request(abi::kNandErase, b) == abi::kErrPerm);
        EXPECT(r.request(abi::kNandProgram, b * 256u + 9u, 1, data) == abi::kErrPerm);
        if (!bad.count(b)) EXPECT(r.request(abi::kNandMarkBad, b) == abi::kErrPerm);
    }
    EXPECT(r.request(abi::kNandErase, block, 1, {}, 0) == abi::kErrInval);
    EXPECT(r.request(abi::kNandErase, block, 2) == abi::kErrInval && r.request(abi::kNandErase, block, 0) == abi::kErrInval);
    EXPECT(r.request(abi::kNandErase, 4096) == abi::kErrInval && r.request(abi::kNandErase, block, 1, data) == abi::kErrInval);
    EXPECT(r.request(77, block) == abi::kErrInval && r.request(abi::kNandProgram, page + 9, 2, data) == abi::kErrInval);
    EXPECT(r.request(abi::kNandProgram, 4096u * 256u - 1u, 0xFFFFFFFFu, data) == abi::kErrInval);
    EXPECT(r.untouched() && c.array == before);
    EXPECT(r.request(abi::kNandProgram, page, 1, data) == abi::kErrExists);
    EXPECT(!c.programs && !c.erases && c.array == before);

    // WP# does not follow
    r.board.wp_stuck = true;
    EXPECT(r.request(abi::kNandErase, block) == abi::kErrPerm && r.request(abi::kNandProgram, page + 9, 1, data) == abi::kErrPerm);
    EXPECT(r.request(abi::kNandMarkBad, block) == abi::kErrPerm && !c.refused && c.array == before && !r.chip->bad(block));
    r.board.wp_stuck = false;

    EXPECT(r.request(abi::kNandErase, block) == 0 && c.erases == 1 && !c.programs);
    Bytes got(8192), two = noise(16384);
    EXPECT(r.sectors(page * 16u, got) && got == Bytes(8192, 0xFF));
    EXPECT(r.request(abi::kNandProgram, page, 2, two) == 0 && c.programs == 2 && c.erases == 1);
    EXPECT(r.sectors(page * 16u, got) && std::equal(got.begin(), got.end(), two.begin()));
    { // the same bytes as other software writes
        model::Chip other;
        write_page(other, page + 1, Bytes(two.begin() + 8192, two.end()));
        EXPECT(c.page(page + 1) == other.page(page + 1));
    }
    EXPECT(r.request(abi::kNandProgram, page + 5, 1, Bytes(8192, 0xFF)) == 0 && c.programs == 2); // stays erased
    // in front of a page that is in use
    EXPECT(r.request(abi::kNandProgram, page + 9, 1, data) == 0 && r.request(abi::kNandProgram, page + 8, 1, data) == abi::kErrExists);
    // raw: as it is, but no marker by accident
    Bytes raw = noise(8640);
    EXPECT((raw[8192] = 0, r.request(abi::kNandProgramRaw, page + 20, 1, raw)) == abi::kErrInval);
    EXPECT((raw[8192] = 0xFF, r.request(abi::kNandProgramRaw, page + 20, 1, raw)) == 0 && c.page(page + 20) == raw);

    // a block that has failed
    c.worn[300] = true;
    EXPECT(r.request(abi::kNandErase, 300) == abi::kErrIo && r.request(abi::kNandProgram, 300 * 256, 1, data) == abi::kErrIo);
    // too many wrong bits in what was just written
    flip_in_step(c, 301 * 256, 0, 30);
    EXPECT(r.request(abi::kNandProgram, 301 * 256, 1, data) != 0);
    EXPECT(r.clean() && !c.refused && !c.wp_high);

    // not certain where the ECC belongs, or data that needs scrambling
    for (const std::vector<uint8_t>& id : {Bytes{0x98, 0xDE, 0x94, 0x82, 0x76, 0x56, 0x04, 0x20}, Bytes{0xAD, 0xDE, 0x94, 0xDA, 0x74, 0xC4, 0, 0}}) {
        Rig o;
        o.board.chip.oob_bytes = 640;
        o.board.chip.id = id;
        EXPECT(o.probe() && !o.chip->writable());
        EXPECT(o.request(abi::kNandErase, 200) == abi::kErrPerm && o.request(abi::kNandProgram, page, 1, data) == abi::kErrPerm);
        EXPECT(o.request(abi::kNandMarkBad, 200) == abi::kErrPerm && o.clean() && o.untouched());
    }
}

void test_mark_bad() {
    const auto expected = [](Bad b) { b[200] = kWorn; return b; };
    const Bad linux_bad{{100, kFactory}, {2000, kWorn}}, uboot_bad{{100, kFactory}, {3000, 1}};
    {
        Rig r;
        model::Chip& c = r.board.chip;
        make_micron(c);
        write_table(c, 4095, false, false, 5, linux_bad), write_table(c, 4094, true, false, 5, linux_bad);
        write_table(c, 4093, false, true, 255, uboot_bad);
        write_page(c, 200 * 256, noise(8192)), write_page(c, 200 * 256 + 1, noise(8192));
        EXPECT(r.probe() && !r.chip->bad(200));
        EXPECT(r.request(abi::kNandMarkBad, 200) == 0 && r.chip->bad(200));
        EXPECT(c.erases == 5 && c.programs == 5); // the block with its marker, three tables, and U-Boot's gets its mirror
        EXPECT(c.page(200 * 256)[8192] == 0 && !c.array.count(200 * 256 + 1));
        uint8_t v = 0;
        EXPECT(parse_table(c, 4095, false, &v) == expected(linux_bad) && v == 6);
        EXPECT(parse_table(c, 4094, false, &v) == expected(linux_bad) && v == 6);
        EXPECT(parse_table(c, 4093, true, &v) == expected(uboot_bad) && v == 0);
        EXPECT(parse_table(c, 4092, true, &v) == expected(uboot_bad) && v == 0);
        EXPECT(!memcmp(&c.page(4093 * 256)[8192 + 8], "Bbt0", 4) && !memcmp(c.page(4094 * 256).data(), "1tbB", 4) && !memcmp(&c.page(4092 * 256)[8192 + 8], "1tbB", 4));
        EXPECT(r.request(abi::kNandMarkBad, 200) == 0 && c.erases == 5); // is bad already
        EXPECT(r.request(abi::kNandErase, 200) == abi::kErrPerm && r.clean());
        const uint32_t programs = c.programs;
        EXPECT(r.probe() && r.chip->bad(200) && r.chip->bad(3000) && r.chip->bad_blocks() == 4 && c.programs == programs);
    }
    { // no tables: the marker only
        Rig r;
        model::Chip& c = r.board.chip;
        make_micron(c);
        EXPECT(r.probe() && r.request(abi::kNandMarkBad, 200) == 0 && c.programs == 1 && c.erases == 1);
        EXPECT(r.probe() && r.chip->bad(200) && c.array.size() == 1 && r.clean());
    }
    { // a block that no longer programs: the tables hold it, without one nothing does
        for (const bool table : {true, false}) {
            Rig r;
            model::Chip& c = r.board.chip;
            make_micron(c);
            if (table) write_table(c, 4095, false, false, 5, linux_bad), write_table(c, 4094, true, false, 5, linux_bad);
            EXPECT(r.probe());
            c.worn[200] = true;
            EXPECT(r.request(abi::kNandMarkBad, 200) == (table ? 0 : abi::kErrIo) && r.chip->bad(200) && r.clean());
            EXPECT(r.probe() && r.chip->bad(200) == table);
        }
    }
    for (const bool single : {true, false}) { // the power goes at each program and erase: what only the tables know stays known
        for (int32_t cut = 0;; ++cut) {
            Rig r;
            model::Chip& c = r.board.chip;
            make_micron(c);
            write_table(c, 4095, false, false, 5, linux_bad);
            if (!single) write_table(c, 4094, true, false, 5, linux_bad);
            EXPECT(r.probe());
            c.cut = cut;
            const int32_t rc = r.request(abi::kNandMarkBad, 200);
            const bool lost = c.dead;
            EXPECT((rc == 0) == !lost);
            EXPECT(r.probe() && r.chip->bad(100) && r.chip->bad(2000) && r.clean());
            if (lost) continue;
            EXPECT(cut == 6 && r.chip->bad(200));
            break;
        }
    }
    { // the mirror cannot be written: the table that is in use stays as it was
        Rig r;
        model::Chip& c = r.board.chip;
        make_micron(c);
        write_table(c, 4095, false, false, 5, linux_bad), write_table(c, 4094, true, false, 5, linux_bad);
        const Bytes main = c.page(4095 * 256);
        EXPECT(r.probe());
        c.worn[4094] = true;
        EXPECT(r.request(abi::kNandMarkBad, 200) == abi::kErrIo && r.chip->bad(200) && c.page(4095 * 256) == main && r.clean());
    }
}

void test_partitions() {
    Rig r;
    make_micron(r.board.chip);
    EXPECT(r.probe());
    static constexpr FixedPart kParts[] = {{"spl", 0, 16384}, {"rest", 16384, 0}, {"beyond", uint64_t{1} << 40, 0}};
    r.disk.fixed_parts = kParts;
    r.disk.fixed_part_count = 3;
    usr::Vec<Partition> parts;
    EXPECT(!strcmp(read_partitions(&r.disk, g_ring, &parts), "fixed") && parts.size() == 2);
    EXPECT(parts[1].number == 2 && parts[1].start == 16384 && parts[1].count == (uint64_t{8} << 30) / 512 - 16384 && !strcmp(parts[1].label, "rest"));
    EXPECT(!r.disk.write_sector && !r.disk.discard && r.disk.sectors == (uint64_t{8} << 30) / 512);
    EXPECT(r.clean() && r.untouched());
}

} // namespace

int main() {
    usr::g_klog_sink = [](const char* t, size_t n) { g_log.append(t, n).push_back('\n'); };
    test_bch();
    test_identify();
    test_read();
    test_read_retry();
    test_tables();
    test_spl();
    test_change();
    test_mark_bad();
    test_partitions();
    printf("nand: %u checks, %u failed\n", g_checks, g_failed);
    return g_failed != 0;
}
