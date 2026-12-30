// Host test of SPI NOR flash against a model of the chips: what they are, by SFDP or by their ID, reads, what changes them, with
// failures and loss of power, and the driver behind the SPI server
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/flash_parts.h"
#include "nor/nor.h"
#include "nor_model.h"

namespace {

using blk::nor::Chip;

struct Direct final : blk::nor::Bus {
    NorModel& chip;
    unsigned transfers = 0;
    explicit Direct(NorModel& c) : chip(c) {}
    bool transfer(const uint8_t* out, uint32_t n_out, uint8_t* in, uint32_t n_in) override {
        std::vector<uint8_t> o(out, out + n_out), i(n_out + n_in);
        o.resize(n_out + n_in);
        chip.transfer(o.data(), i.data(), o.size());
        std::copy(i.begin() + n_out, i.end(), in);
        ++transfers;
        return true;
    }
    void sleep_ms(uint32_t ms) override { g_now += uint64_t{ms} * 1'000'000u; }
    uint64_t now_us() override { return g_now / 1000u; }
};

// "size: opcode of size, ...", sizes in KB; "" for a chip that is not served
std::string describe(NorModel& m) {
    Direct bus(m);
    Chip chip(bus);
    if (!chip.identify()) return chip.answers() ? "unknown" : "";
    const blk::nor::Geometry& g = chip.geometry();
    std::string s = std::to_string(g.bytes >> 10) + ":";
    char type[32];
    for (uint32_t i = 0; i < g.erase_types; ++i) snprintf(type, sizeof(type), " %02x/%u", g.erase[i].opcode, g.erase[i].bytes >> 10), s += type;
    if (!g.pages) s += " bytes";
    if (g.sfdp) s += " sfdp";
    EXPECT(m.fault.empty());
    return s;
}
std::string describe(const char* id, uint32_t kb, const std::string& sfdp = "") {
    NorModel m(id, kb << 10, sfdp);
    m.id.resize(m.id.size() < 3 ? 3 : m.id.size());
    return describe(m);
}

void test_known() {
    EXPECT(describe("\x20\x20\x12\x10", 256) == "256: d8/64");
    EXPECT(describe("\x20\x20\x17", 8192) == "8192: d8/64");
    EXPECT(describe("\x89\x89\x16", 4096) == "4096: d8/64");
    EXPECT(describe("\x1f\x87\x01", 4096) == "4096: 20/4 52/32 d8/64");
    EXPECT(describe("\xbf\x25\x41", 2048) == "2048: 20/4 52/32 d8/64 bytes");
    // The same first three bytes: sectors of 64 KB or of 256 KB, and one that is in no table
    EXPECT(describe("\x01\x20\x18\x03\x01", 16384) == "16384: d8/64");
    EXPECT(describe(std::string("\x01\x20\x18\x03\x00", 5).c_str(), 16384) == "unknown"); // cut at the zero
    NorModel large(std::string("\x01\x20\x18\x03\x00", 5), 16u << 20);
    EXPECT(describe(large) == "16384: d8/256");
    EXPECT(describe("\x01\x20\x18\x4d\x01", 16384) == "unknown");
    // One ID, two kinds of chips: with SFDP all erase types, without it those that both have
    EXPECT(describe("\xc2\x20\x15", 2048) == "2048: 20/4 d8/64");
    EXPECT(describe("\xc2\x20\x15", 2048, make_sfdp(2u << 20, {{12, 0x20}, {15, 0x52}, {16, 0xD8}})) == "2048: 20/4 52/32 d8/64 sfdp");
}

void test_silent() {
    for (const char* line : {"\xff\xff\xff\xff\xff", "\0\0\0\0\0"}) {
        NorModel m(std::string(line, 5), 1u << 20);
        Direct bus(m);
        Chip chip(bus);
        EXPECT(!chip.identify() && !chip.answers() && bus.transfers == 6 && m.fault.empty());
        uint8_t b;
        EXPECT(!chip.read(0, &b, 1) && bus.transfers == 6);
    }
    NorModel m("\x20\x20\x15", 2u << 20);
    m.asleep = true;
    EXPECT(describe(m) == "2048: d8/64");
}

std::string of(const std::string& sfdp) { return describe("\x77\x01\x02", 1024, sfdp); } // an ID of nobody

void test_sfdp() {
    EXPECT(of("") == "unknown");
    EXPECT(of(make_sfdp(2u << 20, {{12, 0x20}, {16, 0xD8}})) == "2048: 20/4 d8/64 sfdp");
    EXPECT(of(make_sfdp(8u << 20, {{16, 0xD8}, {15, 0x52}, {12, 0x20}}, 16)) == "8192: 20/4 52/32 d8/64 sfdp");
    // Sector maps: one with D8h for 8, 32 and 64 KB, one with 4 KB at an end only and two layouts
    const std::string mixed = words({0xFF04'00FFu, 0x0000'7FF3u, 0x0000'7FF5u, 0x001D'FFF9u, 0x0000'7FF5u, 0x0000'7FF3u});
    EXPECT(of(make_sfdp(2u << 20, {{12, 0x20}, {13, 0xD8}, {15, 0xD8}, {16, 0xD8}}, 16, mixed)) == "2048: 20/4 sfdp");
    const std::string ends = words({0x0000'65FCu, 0x0000'0004u, 0x0000'65FDu, 0x0000'0002u, 0x0001'00FEu, 0x0000'7FF1u, 0x00FF'7FF2u, 0x0001'01FFu, 0x00FF'7FF2u, 0x0000'7FF1u});
    EXPECT(of(make_sfdp(16u << 20, {{12, 0x20}, {16, 0xD8}}, 16, ends)) == "16384: sfdp");
    // Without one the same table contradicts itself
    EXPECT(of(make_sfdp(2u << 20, {{12, 0x20}, {13, 0xD8}, {15, 0xD8}, {16, 0xD8}}, 16)) == "2048: sfdp");
    // Read only: opcodes of the whole chip, sizes out of place, another opcode for 4 KB in the first word
    EXPECT(of(make_sfdp(2u << 20, {{12, 0x20}, {16, 0xC7}})) == "2048: sfdp");
    EXPECT(of(make_sfdp(2u << 20, {{12, 0x20}, {16, 0x60}})) == "2048: sfdp");
    EXPECT(of(make_sfdp(2u << 20, {{12, 0x20}, {21, 0xD8}})) == "2048: sfdp");
    EXPECT(of(make_sfdp(2u << 20, {{12, 0xD7}, {16, 0xD8}})) == "2048: sfdp");
    // Not served: more than three address bytes reach, no power of two, another major revision
    EXPECT(of(make_sfdp(32u << 20, {{12, 0x20}})) == "unknown");
    EXPECT(of(make_sfdp(3u << 20, {{12, 0x20}})) == "unknown");
    EXPECT(of(make_sfdp(16u << 20, {{12, 0x20}}, 9, "", 0xFFF5'20E5u)) == "unknown");
    std::string later = make_sfdp(2u << 20, {{12, 0x20}});
    later[5] = 2;
    EXPECT(of(later) == "unknown");
}

// Tables with wrong bytes or an end: never another opcode, never a size that is not the chip's
void test_damaged_sfdp() {
    const std::string map = words({0xFF04'00FFu, 0x0000'7FF3u, 0x0000'7FF5u, 0x001D'FFF9u, 0x0000'7FF5u, 0x0000'7FF3u});
    const std::string good = make_sfdp(2u << 20, {{12, 0x20}, {13, 0xD8}, {15, 0xD8}, {16, 0xD8}}, 16, map);
    NorModel m("\x77\x01\x02", 2u << 20);
    bool wrong = false;
    unsigned served = 0;
    for (size_t cut = 0; cut < good.size(); ++cut) {
        m.sfdp = good.substr(0, cut);
        const std::string s = describe(m);
        wrong |= s != "unknown" && s != "2048: sfdp";
    }
    EXPECT(!wrong && of(good) == "2048: 20/4 sfdp");
    for (unsigned i = 0; i < 20'000; ++i) {
        m.sfdp = good;
        for (uint32_t n = below(4) + 1; n; --n) m.sfdp[below(2) ? below(0x54) : below(static_cast<uint32_t>(good.size()))] = static_cast<char>(g_random());
        Direct bus(m);
        Chip chip(bus);
        if (!chip.identify()) continue;
        const blk::nor::Geometry& g = chip.geometry();
        wrong |= g.bytes < 65536 || g.bytes > (16u << 20) || (g.bytes & (g.bytes - 1)) || g.erase_types > 4;
        for (uint32_t t = 0; t < g.erase_types; ++t)
            wrong |= g.erase[t].bytes < 4096 || g.erase[t].bytes >= g.bytes || !strchr("\x20\x52\xd7\xd8", g.erase[t].opcode) || (t && g.erase[t].bytes <= g.erase[t - 1].bytes);
        ++served;
    }
    EXPECT(!wrong && served > 5'000);
}

void test_read() {
    NorModel m("\x20\x20\x13", 512u << 10);
    Direct bus(m);
    Chip chip(bus);
    EXPECT(chip.identify());
    std::vector<uint8_t> out(m.data.size());
    EXPECT(chip.read(0, out.data(), static_cast<uint32_t>(out.size())) && out == m.data);
    bool same = true;
    for (unsigned i = 0; i < 2'000; ++i) {
        const uint32_t n = below(10'000), at = below(static_cast<uint32_t>(m.data.size()) - n);
        same &= chip.read(at, out.data(), n) && std::equal(out.begin(), out.begin() + n, m.data.begin() + at);
    }
    EXPECT(same);
    const unsigned before = bus.transfers;
    EXPECT(!chip.read(0x80000, out.data(), 1) && !chip.read(0x7ffff, out.data(), 2) && !chip.read(~0u, out.data(), 2) && bus.transfers == before);
    EXPECT(m.fault.empty());
}

// A chip with its bus and driver, as after power-up
struct Setup {
    NorModel& m;
    Direct bus{m};
    Chip chip{bus};
    std::vector<uint8_t> want = m.data; // what it has to hold

    explicit Setup(NorModel& model) : m(model) { EXPECT(chip.identify() && chip.writable()); }
    int32_t erase(uint32_t at, uint32_t bytes, unsigned* asked = nullptr) {
        int32_t r;
        for (unsigned i = 0; (r = chip.erase(at, bytes)) == abi::kErrWouldBlock; ++i, bus.sleep_ms(10)) if (asked) *asked = i + 1;
        if (r == 0) std::fill_n(want.begin() + at, bytes, uint8_t{0xFF});
        return r;
    }
    int32_t program(uint32_t at, uint32_t bytes) {
        std::vector<uint8_t> d(bytes);
        for (uint8_t& b : d) b = static_cast<uint8_t>(g_random());
        const int32_t r = chip.program(at, d.data(), bytes);
        if (r == 0) std::copy(d.begin(), d.end(), want.begin() + at);
        return r;
    }
    bool good() const { return m.fault.empty() && m.data == want; }
};

void test_change() {
    NorModel m("\x20\x20\x15", 2u << 20);
    Setup s(m);
    EXPECT(s.program(0x20000, 256) == abi::kErrExists && !m.changes);
    unsigned asked = 0;
    EXPECT(s.erase(0x20000, 0x10000, &asked) == 0 && asked > 45 && asked < 55 && m.changes == 1 && s.good()); // 512 ms, asked every 10
    EXPECT(s.program(0x20100, 4096) == 0 && m.changes == 17 && s.good());
    EXPECT(s.program(0x20100, 256) == abi::kErrExists && s.program(0x21000, 512) == abi::kErrExists && s.program(0x21100, 512) == 0 && s.good());
    // A read waits for the end, and its result is still there. Another erase cannot start before.
    std::vector<uint8_t> out(1000);
    const uint64_t start = g_now;
    EXPECT(s.chip.erase(0x30000, 0x10000) == abi::kErrWouldBlock && s.chip.erase(0x40000, 0x10000) == abi::kErrWouldBlock && m.changes == 19 + 1);
    EXPECT(s.chip.read(0x10000, out.data(), 1000) && std::equal(out.begin(), out.end(), m.data.begin() + 0x10000) && g_now - start > 512'000'000u);
    EXPECT(s.erase(0x30000, 0x10000) == 0 && m.changes == 20 && s.good());
    EXPECT(s.erase(0x30000, 0x10000) == 0 && m.changes == 21 && s.program(0x3FF00, 256) == 0 && s.good()); // asked twice is done twice
    // Two clients: each gets its own result, whoever asks first after the end. One that never asks holds nobody up for long.
    const unsigned done = m.changes;
    EXPECT(s.chip.erase(0x50000, 0x10000) == abi::kErrWouldBlock);
    s.bus.sleep_ms(3000);
    EXPECT(s.chip.erase(0x60000, 0x10000) == abi::kErrWouldBlock && s.erase(0x50000, 0x10000) == 0 && m.changes == done + 1);
    EXPECT(s.chip.erase(0x60000, 0x10000) == abi::kErrWouldBlock && s.program(0x22000, 256) == 0 && m.changes == done + 3);
    EXPECT(s.erase(0x60000, 0x10000) == 0 && m.changes == done + 3 && s.good());
    EXPECT(s.chip.erase(0x70000, 0x10000) == abi::kErrWouldBlock && (s.bus.sleep_ms(3000), s.erase(0x80000, 0x10000) == 0) && m.changes == done + 5);
    std::fill_n(s.want.begin() + 0x70000, 0x10000, uint8_t{0xFF});
    EXPECT(s.good());
    // Not one of its erases, or no whole pages: nothing is sent
    const unsigned before = m.transactions;
    for (const auto& [at, bytes] : {std::pair{0x1000u, 0x10000u}, {0u, 0x1000u}, {0u, 0u}, {0x200000u, 0x10000u}, {0u, 0x20000u}}) EXPECT(s.chip.erase(at, bytes) == abi::kErrInval);
    for (const auto& [at, bytes] : {std::pair{0x31080u, 256u}, {0x31000u, 100u}, {0x200000u, 256u}, {0x1FFF00u, 512u}}) EXPECT(s.program(at, bytes) == abi::kErrInval);
    EXPECT(m.transactions == before && s.good());
}

void test_protected() {
    // Numonyx: open for the time of a request only
    NorModel m("\x89\x89\x16", 4u << 20);
    for (const uint8_t status : {0x1C, 0x9C, 0x04, 0}) {
        m.status = status;
        Setup s(m);
        EXPECT(s.erase(0, 0x10000) == 0 && m.status == status && s.program(0, 1024) == 0 && m.status == status && s.good());
    }
    m.status = 0x1C, m.fixed = true;
    Setup s(m);
    EXPECT(s.erase(0, 0x10000) == abi::kErrPerm && s.program(1024, 256) == abi::kErrPerm && m.status == 0x1C && s.good());
    // Others: what is protected stays so
    NorModel other("\x20\x20\x15", 2u << 20);
    other.status = 0x08;
    Setup o(other);
    EXPECT(o.erase(0, 0x10000) == abi::kErrPerm && other.status == 0x08 && !other.changes && o.good());
    // Bytes only, or no erase that is known: read only
    for (const auto& [id, sfdp] : {std::pair{"\xbf\x25\x41", std::string()}, {"\x77\x01\x02", make_sfdp(2u << 20, {{16, 0xC7}})}}) {
        NorModel r(id, 2u << 20, sfdp);
        Direct bus(r);
        Chip chip(bus);
        const uint8_t page[256]{};
        EXPECT(chip.identify() && !chip.writable() && chip.erase(0, 0x10000) == abi::kErrInval && chip.program(0, page, 256) == abi::kErrInval && !r.changes);
    }
}

// A cell that does not change, with chips that go on, that remember the error, and that stay busy until it is cleared
void test_worn() {
    for (const auto& [id, stuck] : {std::pair{"\x20\x20\x17", false}, {"\x01\x02\x16\x4d", false}, {"\x01\x02\x16\x4d", true}}) {
        NorModel m(id, 8u << 20);
        m.worn = 0x12345, m.stuck = stuck, m.data[m.worn] = 0;
        Setup s(m);
        EXPECT(s.erase(0x10000, 0x10000) == abi::kErrIo && m.fault.empty() && !(m.status & 0x60));
        s.want = m.data;
        EXPECT(s.erase(0x20000, 0x10000) == 0 && s.program(0x20000, 4096) == 0 && s.good());
        m.worn = 0x20000 + 5000;
        std::vector<uint8_t> zeros(4096);
        EXPECT(s.chip.program(0x21000, zeros.data(), 4096) == abi::kErrIo && m.fault.empty() && !(m.status & 0x60));
        s.want = m.data;
        EXPECT(s.program(0x22000, 512) == 0 && s.good());
    }
}

// The power goes during each of the changes of an update: other blocks keep their data, and a new start does it again
void test_power() {
    for (int cut = 0; cut < 18; ++cut) {
        NorModel m("\x89\x89\x15", 2u << 20);
        m.status = 0x1C;
        Setup s(m);
        m.cut = cut;
        const auto update = [&](Setup& u) { return u.erase(0x10000, 0x10000) == 0 && u.program(0x10000, 4096) == 0; };
        EXPECT(update(s) == (cut == 17));
        const auto around = [&] {
            return std::equal(m.data.begin(), m.data.begin() + 0x10000, s.want.begin()) && std::equal(m.data.begin() + 0x20000, m.data.end(), s.want.begin() + 0x20000);
        };
        EXPECT(around() && m.fault.empty());
        m.dead = false, m.cut = -1, m.ready_at = 0, m.enabled = false, m.status = 0x1C;
        Setup again(m);
        EXPECT(update(again) && around() && again.good() && m.status == 0x1C);
    }
}

// Random requests at random partitions, through the driver and the SPI server: nothing but what they say changes
void test_requests() {
    NorModel m("\x77\x01\x03", 512u << 10, make_sfdp(512u << 10, {{12, 0x20}, {15, 0x52}, {16, 0xD8}}));
    m.erases = {{0x20, 4096}, {0x52, 32768}, {0xD8, 65536}};
    strcpy(m.is.node, "flash@3");
    g_node = "/soc/spi@0", g_files.clear(), g_caps = abi::kCapBlk;
    start_spi_server({&m});
    usr::Vec<blk::BlkDev*> out;
    blk::probe_spi_nor(g_ring, out);
    EXPECT(out.size() == 1);
    blk::BlkDev* const dev = out[0];
    abi::FlashInfo info;
    EXPECT(blk::read_flash(dev, g_ring, abi::kFlashInfoAt, reinterpret_cast<char*>(&info), sizeof(info)) == sizeof(info));
    EXPECT(info.page_bytes == 512 && info.pages_per_block == 8 && info.blocks == 128 && info.erase_sizes == 0x19000 && !info.oob_bytes && info.flags == abi::kFlashWritable);
    EXPECT(blk::read_flash(dev, g_ring, abi::kFlashRawAt, reinterpret_cast<char*>(&info), 512) == abi::kErrInval);

    std::vector<uint8_t> want = m.data;
    unsigned done[2]{}, refused = 0;
    bool same = true;
    for (unsigned i = 0; i < 6'000; ++i) {
        // two partitions with space around them, one can be written
        const uint32_t a = below(300), b = a + 1 + below(300), c = b + below(200), d = c + 1 + below(1024 - c);
        blk::FixedPart parts[2]{{"a", a, b - a, below(2) != 0}, {"b", c, d - c, below(2) != 0}};
        dev->fixed_parts = parts, dev->fixed_part_count = below(20) ? 2 : 0;
        const bool erase = below(2);
        const uint32_t count = erase ? 1u << below(5) : 1 + below(9), step = erase && below(4) ? count : 1, first = below((erase ? 128 : 1024) / step + 1) * step;
        const uint32_t op = below(30) ? (erase ? abi::kFlashErase : abi::kFlashProgram) : below(6);
        std::vector<char> data(op == abi::kFlashProgram ? count * 512 - (below(30) ? 0 : 1) : 0);
        for (char& x : data) x = static_cast<char>(g_random());
        const abi::FlashRequest req{below(50) ? abi::kFlashRequestMagic : 0, op, first, count};
        uint64_t lo = 0, n = 0;
        int32_t r = blk::check_flash_change(dev, req, static_cast<uint32_t>(data.size()), &lo, &n);
        if (r == 0) {
            bool inside = false;
            for (uint32_t p = 0; p < dev->fixed_part_count; ++p) inside |= !parts[p].read_only && lo >= parts[p].start && lo + n <= parts[p].start + parts[p].count;
            same &= inside && lo == first * (op == abi::kFlashErase ? 8u : 1u) && n == count * (op == abi::kFlashErase ? 8u : 1u);
            while ((r = dev->flash->change(dev, g_ring, req, data.data())) == abi::kErrWouldBlock) g_now += 10'000'000u;
            if (r == 0 && op == abi::kFlashErase) std::fill_n(want.begin() + static_cast<long>(lo * 512), n * 512, uint8_t{0xFF});
            else if (r == 0) std::copy(data.begin(), data.end(), want.begin() + static_cast<long>(lo * 512));
            else same &= r == abi::kErrExists && op == abi::kFlashProgram;
        }
        ++(r == 0 ? done[op == abi::kFlashErase] : refused);
        same &= m.data == want;
    }
    EXPECT(same && m.fault.empty() && done[0] > 200 && done[1] > 150 && refused > 1'000);
    dev->release(dev, g_ring);
}

// The whole way: driver, SPI server, chips
void test_driver() {
    NorModel other("\x9f\x9f\x9f", 1u << 20), known("\x20\x20\x15", 2u << 20), unknown("\x77\x01\x02", 1u << 20);
    NorModel own("\x77\x01\x03", 4u << 20, make_sfdp(4u << 20, {{12, 0x20}, {16, 0xD8}}));
    strcpy(other.is.name, "adc"), strcpy(known.is.node, "flash@1"), strcpy(unknown.is.node, "flash@2"), strcpy(own.is.node, "flash@3");
    g_node = "/soc/spi@0";
    const std::string table = "/dev/dt/soc/spi@0/flash@3/partitions/";
    g_files = {{table + "compatible", text("fixed-partitions")}, {table + "#address-cells", cells({1})}, {table + "#size-cells", cells({1})},
               {table + "partition@0/label", text("boot")}, {table + "partition@0/reg", cells({0, 0x100000})}, {table + "partition@0/read-only", ""}};
    g_caps = abi::kCapBlk, g_log.clear();
    start_spi_server({&other, &known, &unknown, &own});
    usr::Vec<blk::BlkDev*> out;
    blk::probe_spi_nor(g_ring, out);
    EXPECT(out.size() == 2 && !other.transactions && g_fids.size() == 2);
    EXPECT(g_log == "spi-nor: ID 20 20 15 ff ff, 2048 KiB, blocks of 64 KiB\n"
                    "spi-nor: no chip that is known, ID 77 01 02 ff ff\n"
                    "spi-nor: ID 77 01 03 ff ff, 4096 KiB by its own parameters, blocks of 4 64 KiB\n");
    EXPECT(out[0]->fixed_part_count == 0 && out[1]->fixed_part_count == 1 && out[1]->fixed_parts[0].read_only && out[1]->fixed_parts[0].count == 2048);
    const NorModel* const models[] = {&known, &own};
    for (size_t d = 0; d < 2; ++d) {
        blk::BlkDev* const dev = out[d];
        const std::vector<uint8_t>& data = models[d]->data;
        EXPECT(dev->sectors * 512u == data.size() && dev->sector_size == 512 && !dev->write_sector);
        std::vector<char> buf(dev->max_copy_bytes);
        bool same = true;
        for (unsigned i = 0; i < 500; ++i) {
            const uint32_t n = (below(dev->max_copy_bytes / 512u) + 1u) * 512u, at = below(static_cast<uint32_t>(dev->sectors) - n / 512u + 1u);
            same &= dev->read_sector(dev, g_ring, at, buf.data(), n) && !memcmp(buf.data(), data.data() + at * 512u, n);
        }
        EXPECT(same && !models[d]->odd);
        EXPECT(!dev->read_sector(dev, g_ring, dev->sectors, buf.data(), 512) && !dev->read_sector(dev, g_ring, dev->sectors - 1, buf.data(), 1024));
        EXPECT(models[d]->fault.empty());
        dev->release(dev, g_ring);
    }
    EXPECT(g_fids.empty() && std::none_of(g_shm.begin(), g_shm.end(), [](const auto& s) { return s != nullptr; }));
}

} // namespace

int main() {
    usr::g_klog_sink = [](const char* t, size_t n) { g_log.append(t, n).push_back('\n'); };
    usr::ring_init(g_ring);
    test_known();
    test_silent();
    test_sfdp();
    test_damaged_sfdp();
    test_read();
    test_change();
    test_protected();
    test_worn();
    test_power();
    test_requests();
    test_driver();
    printf("nor: %u checks, %u failed\n", g_checks, g_failed);
    return g_failed != 0;
}
