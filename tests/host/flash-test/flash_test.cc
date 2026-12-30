// Host test of what NAND and NOR flash have in common, the partitions of a device tree and what may be changed, and of the
// driver for NAND on a memory bus
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../nand-test/model.h"
#include "common/hwio.h"
#include "drivers/flash_parts.h"
#include "kernel.h"

namespace {

using namespace blk;

// A chip of 4 MiB with blocks of 64 KiB
struct Flash : BlkDev {
    usr::Vec<FixedPart> parts;
    static void info(BlkDev* dev, abi::FlashInfo& f) {
        f.page_bytes = 512, f.pages_per_block = 128, f.blocks = static_cast<uint32_t>(dev->sectors / 128);
        f.program_pages = ~0u, f.flags = abi::kFlashWritable;
    }
    static constexpr FlashOps kOps{info, nullptr, nullptr};

    explicit Flash(const char* node = "/dev/dt/soc/flash@0") {
        sectors = 8192;
        flash = &kOps;
        read_flash_parts(g_ring, node, sectors * 512u, parts);
        fixed_parts = parts.data(), fixed_part_count = static_cast<uint32_t>(parts.size());
        EXPECT(g_open.empty());
    }
    bool may_change(uint32_t first, uint32_t count, uint32_t op = abi::kFlashProgram) {
        uint64_t lo = 0, n = 0;
        const int32_t r = check_flash_change(this, {abi::kFlashRequestMagic, op, first, count}, count * 512u, &lo, &n);
        if (r != abi::kErrOk && r != (op ? abi::kErrPerm : abi::kErrInval)) EXPECT(!"another error");
        return r == abi::kErrOk && lo == first && n == count;
    }
};

const std::string kTable = "/dev/dt/soc/flash@0/partitions/";

void make_tree() {
    g_files = {
        {"/dev/dt/soc/flash@0/reg", cells({0})},
        {kTable + "compatible", text("fixed-partitions")},
        {kTable + "#address-cells", cells({1})},
        {kTable + "#size-cells", cells({1})},
        {kTable + "partition@0/label", text("boot")},
        {kTable + "partition@0/read-only", ""},
        {kTable + "partition@0/reg", cells({0, 0x40000})},
        {kTable + "partition@100000/reg", cells({0x100000, 0x300000})},
        {kTable + "partition@40000/label", text("a name that is longer than others")},
        {kTable + "partition@40000/reg", cells({0x40000, 0x20000})},
    };
}

void test_tree() {
    make_tree();
    Flash f;
    EXPECT(f.parts.size() == 3);
    EXPECT(!strcmp(f.parts[0].label, "boot") && f.parts[0].start == 0 && f.parts[0].count == 512 && f.parts[0].read_only);
    EXPECT(!strcmp(f.parts[1].label, "partition@100000") && f.parts[1].start == 2048 && f.parts[1].count == 6144 && !f.parts[1].read_only);
    EXPECT(!strcmp(f.parts[2].label, "a name that is longer t") && f.parts[2].start == 512 && f.parts[2].count == 256 && !f.parts[2].read_only);
    // a partition from its first to its last sector, nothing beyond it, between two or of a read-only one
    EXPECT(f.may_change(512, 256) && f.may_change(512, 1) && f.may_change(767, 1) && f.may_change(2048, 6144) && f.may_change(8191, 1));
    EXPECT(!f.may_change(0, 1) && !f.may_change(511, 1) && !f.may_change(511, 2) && !f.may_change(767, 2) && !f.may_change(768, 1));
    EXPECT(!f.may_change(2047, 1) && !f.may_change(2047, 2) && !f.may_change(512, 2048) && !f.may_change(0, 8192));
    EXPECT(!f.may_change(512, 1, 0));
    // cells of 64 bits
    g_files[kTable + "#address-cells"] = cells({2});
    g_files[kTable + "partition@0/reg"] = cells({0, 0, 0x40000});
    g_files[kTable + "partition@40000/reg"] = cells({0, 0x40000, 0x20000});
    g_files[kTable + "partition@100000/reg"] = cells({0, 0x100000, 0x300000});
    EXPECT(Flash().parts.size() == 3 && Flash().parts[2].start == 512);
    g_files[kTable + "partition@40000/reg"] = cells({1, 0x40000, 0x20000});
    EXPECT(Flash().parts.empty());
}

// One wrong entry, and nothing can be changed.
void test_wrong_tree() {
    const std::pair<const char*, std::string> kWrong[] = {
        {"compatible", text("other-partitions")}, {"#address-cells", cells({3})}, {"#address-cells", cells({0})}, {"#size-cells", ""},
        {"partition@40000/reg", cells({0x40000, 0})}, {"partition@40000/reg", cells({0x40000, 0x3C1000})}, {"partition@40000/reg", cells({0x400000, 0x1000})},
        {"partition@40000/reg", cells({0x40000, 0xFFFFFE00})}, {"partition@40000/reg", cells({0x40001, 0x20000})}, {"partition@40000/reg", cells({0x40000, 0x20001})},
        {"partition@40000/reg", cells({0x40000})}, {"partition@40000/reg", ""}, {"partition@40000/reg", cells({0, 0x40000, 0x20000})},
    };
    for (const auto& [name, value] : kWrong) {
        make_tree();
        g_files[kTable + name] = value;
        Flash f;
        EXPECT(f.parts.empty() && !f.may_change(512, 256) && !f.may_change(2048, 1));
    }
    make_tree();
    EXPECT(!Flash("/dev/dt/soc/flash@1").may_change(512, 1));
    g_files = {{"/dev/dt/soc/flash@0/reg", cells({0})}};
    EXPECT(!Flash().may_change(512, 1));
}

// Partitions that may overlap: what can be changed is in one that is writable and in none that is read-only.
void test_random() {
    unsigned allowed = 0, wrong = 0;
    for (uint32_t round = 0; round < 300u; ++round) {
        make_tree();
        for (auto it = g_files.lower_bound(kTable + "p"); it != g_files.end();) it = g_files.erase(it);
        std::vector<std::pair<uint32_t, uint32_t>> writable, closed;
        for (uint32_t i = below(6); i; --i) {
            const uint32_t start = below(8192), count = 1u + below(8192u - start);
            const std::string at = kTable + "p@" + std::to_string(i) + "/";
            g_files[at + "reg"] = cells({start * 512u, count * 512u});
            const bool ro = below(2) != 0;
            if (ro) g_files[at + "read-only"] = "";
            (ro ? closed : writable).push_back({start, start + count});
        }
        Flash f;
        for (uint32_t i = 0; i < 100u; ++i) {
            const uint32_t first = below(8192), count = 1u + below(std::min(8192u - first, 1u << below(12)));
            bool ok = false;
            for (const auto& [lo, hi] : writable) ok = ok || (first >= lo && first + count <= hi);
            for (const auto& [lo, hi] : closed) ok = ok && (first + count <= lo || first >= hi);
            allowed += ok;
            wrong += ok != f.may_change(first, count);
        }
    }
    EXPECT(!wrong && allowed > 1000u);
}

void test_path() {
    usr::Vec<char> path;
    g_node = "/soc/flash@0";
    EXPECT(usr::dt_node_path(g_ring, 0, path) && !strcmp(path.data(), "/dev/dt/soc/flash@0"));
    path.clear();
    EXPECT(!usr::dt_node_path(g_ring, 1, path));
}

// --- NAND on a memory bus ---

struct {
    model::Chip chip;
    uint32_t width = 1, command = 2, address = 4; // bytes of an access, offsets
    std::string fault;
} g_nand;

// Counts the time of an access and tells where it goes: 0 the data, 1 the commands, 2 the addresses
uint32_t nand_latch(uintptr_t addr, uint32_t bytes) {
    const uintptr_t at = addr - 0x20000000u;
    if (bytes != g_nand.width) g_nand.fault = "an access of the wrong width";
    if (at && at != g_nand.command && at != g_nand.address) g_nand.fault = "an access beside the chip";
    g_nand.chip.now = g_now += 250;
    return at == g_nand.command ? 1u : at == g_nand.address ? 2u : 0u;
}

const std::vector<uint8_t> kIdSlc = {0x20, 0xF1, 0x80, 0x1D, 0x20, 0xF1, 0x80, 0x1D};
const std::string kNand = "/dev/dt/nand@20000000";

} // namespace

uint32_t usr::host_mmio_read(uintptr_t addr, uint32_t bytes) {
    if (nand_latch(addr, bytes)) g_nand.fault = "read of a latch";
    return g_nand.chip.read() | (bytes == 2u ? 0xA500u : 0u);
}
void usr::host_mmio_write(uintptr_t addr, uint32_t bytes, uint32_t val) {
    const uint32_t which = nand_latch(addr, bytes);
    if (val > 0xFFu) g_nand.fault = "more than the chip's eight bits";
    const auto v = static_cast<uint8_t>(val);
    if (which == 1u && v == 0xEF) g_nand.chip.begin_features();
    which == 1u ? g_nand.chip.command(v) : which == 2u ? g_nand.chip.address(v) : g_nand.chip.write(v);
}

namespace {

BlkDev* probe_nand(const std::vector<uint8_t>& id, uint32_t window = 8) {
    model::Chip& c = g_nand.chip = {};
    c.page_bytes = 2048, c.oob_bytes = 64, c.pages_per_block = 64, c.blocks = 1024;
    c.id = id, c.wp_high = true;
    g_nand.fault.clear(), g_log.clear();
    abi::PlatformDevInfo info{};
    info.mmio_va = 0x20000000u, info.mmio_size = window;
    return probe_bus_nand(g_ring, info, 0);
}

void test_bus_nand() {
    g_node = "/nand@20000000";
    for (const uint32_t width : {1u, 2u}) {
        g_nand.width = width, g_nand.command = 4, g_nand.address = 2;
        g_files = {
            {kNand + "/command-offset", cells({4})},
            {kNand + "/address-offset", cells({2})},
            {kNand + "/partitions/compatible", text("fixed-partitions")},
            {kNand + "/partitions/#address-cells", cells({1})},
            {kNand + "/partitions/#size-cells", cells({1})},
            {kNand + "/partitions/partition@0/label", text("boot")},
            {kNand + "/partitions/partition@0/reg", cells({0, 0x40000})},
            {kNand + "/partitions/partition@0/read-only", ""},
            {kNand + "/partitions/partition@40000/label", text("data")},
            {kNand + "/partitions/partition@40000/reg", cells({0x40000, 0x40000})},
        };
        if (width == 2u) g_files[kNand + "/reg-io-width"] = cells({2});
        BlkDev* const d = probe_nand(kIdSlc);
        EXPECT(d && d->sectors == 262144 && d->fixed_part_count == 2 && !d->write_sector && g_log.find("ST chip") != std::string::npos);
        if (!d) return;
        // block 2 is in the writable partition, 1 and 4 are not
        const auto change = [&](uint32_t op, uint32_t first, std::vector<char> data = {}) {
            const abi::FlashRequest req{abi::kFlashRequestMagic, op, first, 1};
            uint64_t lo = 0, n = 0;
            const int32_t r = check_flash_change(d, req, static_cast<uint32_t>(data.size()), &lo, &n);
            return r != abi::kErrOk ? r : d->flash->change(d, g_ring, req, data.data());
        };
        std::vector<char> page(2048), got(2048);
        for (char& c : page) c = static_cast<char>(below(256));
        EXPECT(change(abi::kFlashErase, 1) == abi::kErrPerm && change(abi::kFlashErase, 4) == abi::kErrPerm && change(abi::kFlashProgram, 127, page) == abi::kErrPerm);
        EXPECT(!g_nand.chip.programs && !g_nand.chip.erases);
        EXPECT(change(abi::kFlashErase, 2) == 0 && change(abi::kFlashProgram, 130, page) == 0 && g_nand.chip.programs == 1 && g_nand.chip.erases == 1);
        EXPECT(d->read_sector(d, g_ring, 520, got.data(), got.size()) && got == page);
        EXPECT(g_nand.fault.empty() && g_nand.chip.fault.empty() && g_open.empty());
        d->release(d, g_ring);
    }
    const auto good = g_files;
    // what does not fit into the window, or is the data itself: no access
    for (const auto& [name, value] : {std::pair{"command-offset", 8u}, {"command-offset", 0u}, {"command-offset", 3u}, {"command-offset", 2u}, {"address-offset", 7u}, {"reg-io-width", 4u}}) {
        g_files = good;
        g_files[kNand + "/" + name] = cells({value});
        const uint64_t before = g_now;
        EXPECT(!probe_nand(kIdSlc) && g_now == before && g_log.find("no registers") != std::string::npos);
    }
    g_files = good;
    g_files.erase(kNand + "/address-offset");
    EXPECT(!probe_nand(kIdSlc));
    // chips that are not known, or that need more than the software corrects, are named and nothing else
    g_files = good;
    EXPECT(!probe_nand({0x2C, 0x55, 0x00, 0x00, 0x2C, 0x55, 0x00, 0x00}) && g_log.find("no chip that is known, ID 2c 55") != std::string::npos);
    EXPECT(!probe_nand({0x98, 0xD7, 0x94, 0x32, 0x76, 0x56, 0x09, 0x00}) && g_log.find("too weak for the chip, ID 98 d7") != std::string::npos);
    EXPECT(!probe_nand({0xFF, 0xFF, 0xFF, 0xFF}) && !g_nand.chip.programs && !g_nand.chip.erases && g_nand.fault.empty());
}

} // namespace

int main() {
    usr::g_klog_sink = [](const char* t, size_t n) { g_log.append(t, n).push_back('\n'); };
    usr::ring_init(g_ring);
    test_tree();
    test_wrong_tree();
    test_random();
    test_path();
    test_bus_nand();
    printf("flash: %u checks, %u failed\n", g_checks, g_failed);
    return g_failed != 0;
}
