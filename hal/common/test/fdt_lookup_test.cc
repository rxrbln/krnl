// Host test of the Devicetree property and phandle lookup of kDevMapDtProp/kDevMapDtPhandle and its user helper,
// on generated trees, malformed ones and random corruptions of them
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "fake-kernel.h"

#include <map>
#include <pthread.h>
#include <memory>
#include <random>
#include <vector>

#include "hal/fdt_lookup.h"
#include "../../aarch64/apple-silicon/platform.h"
#include "common/fdt_prop.h"

using hal::fdt::Lookup;

namespace {

// Builds an FDT v17 blob
struct Builder {
    std::vector<uint8_t> st;
    std::string strings;
    std::map<std::string, uint32_t> names;

    void be32(uint32_t v) {
        for (int s = 24; s >= 0; s -= 8) st.push_back(static_cast<uint8_t>(v >> s));
    }
    void pad() {
        while (st.size() % 4) st.push_back(0);
    }
    uint32_t begin(const std::string& name) {
        const uint32_t off = static_cast<uint32_t>(st.size());
        be32(hal::fdt::kTokBeginNode);
        st.insert(st.end(), name.begin(), name.end());
        st.push_back(0);
        pad();
        return off;
    }
    void end() { be32(hal::fdt::kTokEndNode); }
    uint32_t name_off(const std::string& n) {
        auto it = names.find(n);
        if (it != names.end()) return it->second;
        const uint32_t off = static_cast<uint32_t>(strings.size());
        strings += n;
        strings += '\0';
        return names[n] = off;
    }
    void prop(const std::string& name, const std::vector<uint8_t>& v) { prop_raw(name_off(name), v, static_cast<uint32_t>(v.size())); }
    void prop_raw(uint32_t nameoff, const std::vector<uint8_t>& v, uint32_t len) {
        be32(hal::fdt::kTokProp);
        be32(len);
        be32(nameoff);
        st.insert(st.end(), v.begin(), v.end());
        pad();
    }
    void cells(const std::string& name, std::initializer_list<uint32_t> c) {
        std::vector<uint8_t> v;
        for (uint32_t x : c)
            for (int s = 24; s >= 0; s -= 8) v.push_back(static_cast<uint8_t>(x >> s));
        prop(name, v);
    }
    void str(const std::string& name, const std::string& s) {
        std::vector<uint8_t> v(s.begin(), s.end());
        v.push_back(0);
        prop(name, v);
    }
    std::vector<uint8_t> finish() {
        be32(hal::fdt::kTokEnd);
        const uint32_t off_rsv = 40, off_struct = 56, size_struct = static_cast<uint32_t>(st.size());
        const uint32_t off_strings = off_struct + size_struct, total = off_strings + static_cast<uint32_t>(strings.size());
        std::vector<uint8_t> b(total);
        const uint32_t hdr[10] = {hal::fdt::kMagic, total, off_struct, off_strings, off_rsv, 17, 16, 0,
                                  static_cast<uint32_t>(strings.size()), size_struct};
        for (int i = 0; i < 10; ++i) abi::wr_be32(b.data() + i * 4, hdr[i]);
        std::copy(st.begin(), st.end(), b.begin() + off_struct);
        std::copy(strings.begin(), strings.end(), b.begin() + off_strings);
        return b;
    }
};

// Exact-size heap copy: ASan reports any read past the blob
struct Blob {
    std::unique_ptr<uint8_t[]> p;
    size_t n = 0;
    explicit Blob(const std::vector<uint8_t>& v) : p(new uint8_t[v.size()]), n(v.size()) { std::copy(v.begin(), v.end(), p.get()); }
    bool parse(hal::fdt::FdtView& fdt) const { return hal::fdt::FdtView::parse(reinterpret_cast<uintptr_t>(p.get()), fdt, n); }
};

struct Tree {
    std::vector<uint8_t> blob;
    uint32_t root, soc, dc, i2c, gpio, car, a, b, self, nocells, huge, agx, rsv, rgn;
};

// A display controller with an I2C bus, a GPIO, clocks and the usual malformations of phandle lists
Tree make_tree() {
    Tree t{};
    Builder f;
    t.root = f.begin("");
    f.cells("#address-cells", {1});
    f.cells("#size-cells", {1});
    t.soc = f.begin("soc");
    f.str("compatible", "simple-bus");
    f.cells("#address-cells", {1});
    f.cells("#size-cells", {1});
    f.cells("ranges", {0, 0x50000000, 0x30000000});
    t.dc = f.begin("dc@4200000");
    f.str("compatible", "vendor,dc");
    f.cells("reg", {0x4200000, 0x40000});
    f.cells("vendor,head", {1});
    f.prop("vendor,enabled", {});
    f.cells("vendor,ddc-i2c-bus", {2});
    f.cells("vendor,hpd-gpio", {3, 111, 0});
    f.cells("clocks", {4, 27, 4, 179});
    f.cells("x-gpios", {0, 3, 5, 1});
    f.cells("missing", {99});
    f.cells("odd", {3, 1});
    f.prop("short", {0, 0, 0, 3, 0});
    f.cells("nocells", {7, 1});
    f.cells("huge", {8, 1});
    f.cells("zero", {0});
    f.end();
    t.i2c = f.begin("i2c@7000c700");
    f.cells("reg", {0x2000c700, 0x100});
    f.cells("phandle", {2});
    f.end();
    t.agx = f.begin("gpu@4000000");
    f.cells("reg", {0x4000000, 0x40000, 0x5000000, 0x1000000});
    f.prop("reg-names", {'a', 's', 'c', 0, 's', 'g', 'x', 0});
    f.cells("memory-region", {10, 11, 4, 99, 12});
    f.prop("memory-region-names", {'t', 't', 'b', 's', 0, 'o', 'f', 'f', 0, 'c', 'a', 'r', 0});
    f.end();
    t.gpio = f.begin("gpio@6000d000");
    f.cells("reg", {0x1000d000, 0x1000});
    f.cells("#gpio-cells", {2});
    f.cells("phandle", {3});
    f.end();
    f.end();
    t.car = f.begin("car@60006000");
    f.cells("reg", {0x60006000, 0x1000});
    f.cells("#clock-cells", {1});
    f.cells("phandle", {4});
    f.end();
    t.rsv = f.begin("reserved-memory");
    f.cells("#address-cells", {1});
    f.cells("#size-cells", {1});
    f.prop("ranges", {});
    t.rgn = f.begin("ttbs@80000000");
    f.cells("reg", {0x80000000, 0x4000});
    f.cells("phandle", {10});
    f.end();
    f.begin("off@90000000");
    f.cells("reg", {0x90000000, 0x4000});
    f.str("status", "disabled");
    f.cells("phandle", {11});
    f.end();
    f.begin("nested");
    f.cells("#address-cells", {1});
    f.cells("#size-cells", {1});
    f.begin("deep@a0000000");
    f.cells("reg", {0xa0000000, 0x4000});
    f.cells("phandle", {12});
    f.end();
    f.end();
    f.end();
    // Cycles: a and b refer to each other, self to itself
    t.a = f.begin("a");
    f.cells("phandle", {5});
    f.cells("link", {6});
    f.end();
    t.b = f.begin("b");
    f.cells("phandle", {6});
    f.cells("link", {5});
    f.end();
    t.self = f.begin("self");
    f.cells("linux,phandle", {9});
    f.cells("link", {9});
    f.cells("#link-cells", {0});
    f.end();
    t.nocells = f.begin("nocells");
    f.cells("phandle", {7});
    f.end();
    t.huge = f.begin("huge");
    f.cells("phandle", {8});
    f.cells("#gpio-cells", {0xFFFFFFFFu});
    f.end();
    f.end();
    t.blob = f.finish();
    return t;
}

void expect(bool ok, const char* what, int line) { fake::check(ok, what, line); }
#define EXPECT(x) expect((x), #x, __LINE__)

std::string prop_str(const hal::fdt::FdtView& fdt, uint32_t node, const char* name, Lookup& rc) {
    const uint8_t* d = nullptr;
    uint32_t n = 0;
    rc = hal::fdt::node_prop(fdt, node, name, d, n);
    return rc == Lookup::kOk ? std::string(reinterpret_cast<const char*>(d), n) : std::string();
}

void test_walk_offsets(const Tree& t, const hal::fdt::FdtView& fdt) {
    std::map<std::string, uint32_t> got;
    EXPECT(fdt.walk([&](const hal::fdt::Node& n) {
        std::string p(n.path(nullptr, 0), '\0');
        n.path(p.data(), p.size() + 1u);
        got[p] = n.offset;
    }));
    EXPECT(got["/"] == t.root);
    EXPECT(got["/soc"] == t.soc);
    EXPECT(got["/soc/dc@4200000"] == t.dc);
    EXPECT(got["/car@60006000"] == t.car);
    EXPECT(got["/huge"] == t.huge);
}

// Deeper than the old 16 levels with a path over the old 256 bytes: every node, parents, cells, paths complete
void test_deep_paths() {
    Builder f;
    f.begin("");
    f.cells("#address-cells", {1});
    f.cells("#size-cells", {0});
    const auto ch = f.begin("chosen");
    f.str("stdout-path", "serial0:115200n8");
    f.end();
    f.begin("aliases");
    f.str("serial0", "/bus-level-0@0/bus-level-1@1000/uart@3f8");
    f.end();
    std::string want;
    std::vector<std::string> paths;
    constexpr int kLevels = 70;
    for (int i = 0; i < kLevels; ++i) {
        const std::string name = "bus-level-" + std::to_string(i) + "@" + std::to_string(i * 4096);
        want += "/" + name;
        paths.push_back(want);
        f.begin(name);
        f.cells("#address-cells", {static_cast<uint32_t>(1 + i % 2)});
        if (i == 1) {
            f.begin("uart@3f8");
            f.cells("reg", {0x3f8});
            f.end();
        }
    }
    f.cells("leaf", {1});
    for (int i = 0; i < kLevels; ++i) f.end();
    f.end();
    (void)ch;
    const Blob b(f.finish());
    hal::fdt::FdtView fdt;
    EXPECT(b.parse(fdt));
    size_t seen = 0, right = 0, cells_ok = 0;
    bool uart = false, starts = true;
    EXPECT(fdt.walk([&](const hal::fdt::Node& n) {
        ++seen;
        std::string p(n.path(nullptr, 0), '\0');
        n.path(p.data(), p.size() + 1u);
        if (hal::fdt::detail::str_starts_with(n.name, "bus-level-") && p == paths[n.depth - 1u]) ++right;
        hal::fdt::Node a;
        if (n.depth >= 2 && n.parent_addr_cells == 1u + (n.depth - 2u) % 2u && n.ancestor(n.depth - 1u, a) &&
            a.addr_cells == n.parent_addr_cells && hal::fdt::detail::str_starts_with(a.name, "bus-level-"))
            ++cells_ok;
        if (hal::fdt::detail::str_eq(n.name, "uart@3f8")) uart = n.path_is("/bus-level-0@0/bus-level-1@4096/uart@3f8");
        if (n.depth >= 2 && !n.path_starts_with("/bus-level-0@0/")) starts = false;
        if (n.depth == 0 && (!n.path_is("/") || n.path_starts_with("/x"))) starts = false;
    }));
    // root, chosen, aliases, the levels, the uart
    EXPECT(seen == 3u + kLevels + 1u);
    EXPECT(right == static_cast<size_t>(kLevels));
    EXPECT(cells_ok == static_cast<size_t>(kLevels)); // levels 1.. and the uart
    EXPECT(uart && starts);
    EXPECT(paths.back().size() > 1000u);

    // A path cut by a small buffer stays terminated and reports the full length
    char small[8];
    size_t full = 0;
    fdt.walk([&](const hal::fdt::Node& n) {
        if (n.depth == 4) full = n.path(small, sizeof(small));
    });
    EXPECT(full == std::string("/bus-level-0@0/bus-level-1@4096/bus-level-2@8192/bus-level-3@12288").size() &&
           std::string(small) == "/bus-le");

    // stdout-path through an alias with ":options"; the alias points at bus-level-1@1000, not @4096
    const char* sp = nullptr;
    size_t sl = 0;
    EXPECT(fdt.stdout_path(sp, sl) && std::string(sp, sl) == "/bus-level-0@0/bus-level-1@1000/uart@3f8");
}

// Blobs a bootloader could pass: very deep, cut off, unbalanced. walk() takes constant stack, runs on a 64 KiB
// thread stack here, and refuses a malformed block before the first node.
struct Walked {
    bool ok = false;
    size_t nodes = 0;
    uint32_t max_depth = 0;
};

Walked walk_small_stack(const std::vector<uint8_t>& v) {
    struct Arg {
        const std::vector<uint8_t>* v;
        Walked w;
    } arg{&v, {}};
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 64u * 1024u);
    pthread_t th;
    pthread_create(&th, &attr, [](void* p) -> void* {
        auto* a = static_cast<Arg*>(p);
        const Blob b(*a->v);
        hal::fdt::FdtView fdt;
        if (!b.parse(fdt)) return nullptr;
        a->w.ok = fdt.walk([&](const hal::fdt::Node& n) {
            ++a->w.nodes;
            if (n.depth > a->w.max_depth) a->w.max_depth = n.depth;
        });
        return nullptr;
    }, &arg);
    pthread_join(th, nullptr);
    pthread_attr_destroy(&attr);
    return arg.w;
}

void test_crafted() {
    constexpr uint32_t kDeep = 100000;
    {
        Builder f;
        for (uint32_t i = 0; i < kDeep; ++i) f.begin("");
        for (uint32_t i = 0; i < kDeep; ++i) f.end();
        const Walked w = walk_small_stack(f.finish());
        EXPECT(w.ok && w.nodes == kDeep && w.max_depth == kDeep - 1u);
    }
    {
        Builder f; // never closed
        for (uint32_t i = 0; i < kDeep; ++i) f.begin("");
        const Walked w = walk_small_stack(f.finish());
        EXPECT(!w.ok && w.nodes == 0);
    }
    auto bad = [](const char* what, auto&& build) {
        Builder f;
        build(f);
        const Walked w = walk_small_stack(f.finish());
        expect(!w.ok && w.nodes == 0, what, __LINE__);
    };
    bad("END_NODE above the top", [](Builder& f) { f.begin(""); f.end(); f.end(); });
    bad("END inside a node", [](Builder& f) { f.begin(""); f.begin("a"); f.end(); });
    bad("property after a subnode", [](Builder& f) { f.begin(""); f.begin("a"); f.end(); f.cells("late", {1}); f.end(); });
    bad("property outside a node", [](Builder& f) { f.cells("x", {1}); f.begin(""); f.end(); });
    bad("property past the block", [](Builder& f) { f.begin(""); f.prop_raw(f.name_off("x"), {1, 2, 3, 4}, 0x10000); f.end(); });
    bad("property length wrapping its alignment", [](Builder& f) { f.begin(""); f.prop_raw(f.name_off("x"), {}, 0xfffffffdu); f.end(); });
    bad("name offset past the strings", [](Builder& f) { f.begin(""); f.prop_raw(0x7fffffff, {}, 0); f.end(); });
    bad("unknown token", [](Builder& f) { f.begin(""); f.be32(7); f.end(); });
    {
        Builder f; // the block ends inside a node name
        f.begin("");
        f.begin("abcdefgh");
        f.end();
        f.end();
        std::vector<uint8_t> v = f.finish();
        abi::wr_be32(v.data() + 36, 4u + 4u + 4u + 4u);
        const Walked w = walk_small_stack(v);
        EXPECT(!w.ok && w.nodes == 0);
    }
    {
        Builder f; // FDT_END missing: the block ends after the root
        f.begin("");
        f.end();
        std::vector<uint8_t> v = f.finish();
        abi::wr_be32(v.data() + 36, abi::rd_be32(v.data() + 36) - 4u);
        const Walked w = walk_small_stack(v);
        EXPECT(!w.ok && w.nodes == 0);
    }
}

void test_node_prop(const Tree& t, const hal::fdt::FdtView& fdt) {
    Lookup rc;
    EXPECT(prop_str(fdt, t.dc, "compatible", rc) == std::string("vendor,dc\0", 10) && rc == Lookup::kOk);
    const uint8_t* d = nullptr;
    uint32_t n = 0;
    EXPECT(hal::fdt::node_prop(fdt, t.dc, "vendor,head", d, n) == Lookup::kOk && n == 4 && abi::rd_be32(d) == 1);
    EXPECT(hal::fdt::node_prop(fdt, t.dc, "vendor,enabled", d, n) == Lookup::kOk && n == 0);
    EXPECT(hal::fdt::node_prop(fdt, t.dc, "vendor,absent", d, n) == Lookup::kNoProp);
    // A property of a child or a sibling is not one of the node
    EXPECT(hal::fdt::node_prop(fdt, t.soc, "reg", d, n) == Lookup::kNoProp);
    EXPECT(hal::fdt::node_prop(fdt, t.dc, "phandle", d, n) == Lookup::kNoProp);
    // Prefixes and extensions of a name do not match
    EXPECT(hal::fdt::node_prop(fdt, t.dc, "vendor,hea", d, n) == Lookup::kNoProp);
    EXPECT(hal::fdt::node_prop(fdt, t.dc, "vendor,headx", d, n) == Lookup::kNoProp);
    EXPECT(hal::fdt::node_prop(fdt, t.dc, "", d, n) == Lookup::kNoProp);
    // Node offsets that are no FDT_BEGIN_NODE
    EXPECT(hal::fdt::node_prop(fdt, t.dc + 4, "reg", d, n) == Lookup::kNoNode);
    EXPECT(hal::fdt::node_prop(fdt, t.dc + 1, "reg", d, n) == Lookup::kNoNode);
    EXPECT(hal::fdt::node_prop(fdt, fdt.struct_size(), "reg", d, n) == Lookup::kNoNode);
    EXPECT(hal::fdt::node_prop(fdt, fdt.struct_size() - 2, "reg", d, n) == Lookup::kNoNode);
    EXPECT(hal::fdt::node_prop(fdt, 0xFFFFFFFCu, "reg", d, n) == Lookup::kNoNode);
}

void test_phandle(const Tree& t, const hal::fdt::FdtView& fdt) {
    hal::fdt::PhandleTarget tg{};
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "vendor,ddc-i2c-bus", nullptr, 0, tg) == Lookup::kOk);
    EXPECT(tg.node == t.i2c && tg.phandle == 2 && tg.reg_phys == 0x7000c700u && tg.cell_count == 0);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "vendor,ddc-i2c-bus", nullptr, 1, tg) == Lookup::kNoEntry);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "vendor,hpd-gpio", "#gpio-cells", 0, tg) == Lookup::kOk);
    EXPECT(tg.node == t.gpio && tg.reg_phys == 0x6000d000u && tg.cell_count == 2 && abi::rd_be32(tg.cells) == 111 &&
           abi::rd_be32(tg.cells + 4) == 0);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "vendor,hpd-gpio", "#gpio-cells", 1, tg) == Lookup::kNoEntry);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "clocks", "#clock-cells", 1, tg) == Lookup::kOk);
    EXPECT(tg.node == t.car && tg.reg_phys == 0x60006000u && tg.cell_count == 1 && abi::rd_be32(tg.cells) == 179);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "clocks", "#clock-cells", 2, tg) == Lookup::kNoEntry);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "clocks", "#clock-cells", 0xFFFFFFFFu, tg) == Lookup::kNoEntry);
    // Without the cells name every cell is taken for a phandle: 27 has no node
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "clocks", nullptr, 1, tg) == Lookup::kNoTarget);
    // A zero phandle is an empty entry of one cell
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "x-gpios", "#gpio-cells", 0, tg) == Lookup::kNoEntry);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "x-gpios", "#gpio-cells", 1, tg) == Lookup::kOk && tg.node == t.gpio &&
           abi::rd_be32(tg.cells) == 5 && abi::rd_be32(tg.cells + 4) == 1);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "zero", nullptr, 0, tg) == Lookup::kNoEntry);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "missing", nullptr, 0, tg) == Lookup::kNoTarget);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "absent", nullptr, 0, tg) == Lookup::kNoProp);
    // Specifier running past the property, length no multiple of a cell, target without or with absurd #cells
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "odd", "#gpio-cells", 0, tg) == Lookup::kMalformed);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "short", nullptr, 0, tg) == Lookup::kMalformed);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "nocells", "#gpio-cells", 0, tg) == Lookup::kMalformed);
    EXPECT(hal::fdt::node_phandle(fdt, t.dc, "huge", "#gpio-cells", 0, tg) == Lookup::kMalformed);
    // Cycles are only looked up, never followed
    EXPECT(hal::fdt::node_phandle(fdt, t.a, "link", nullptr, 0, tg) == Lookup::kOk && tg.node == t.b && tg.reg_phys == 0);
    EXPECT(hal::fdt::node_phandle(fdt, t.b, "link", nullptr, 0, tg) == Lookup::kOk && tg.node == t.a);
    EXPECT(hal::fdt::node_phandle(fdt, t.self, "link", "#link-cells", 0, tg) == Lookup::kOk && tg.node == t.self);
}

// Further reg entries and /reserved-memory regions of kDevMapPlatform and kDevMapPlatformRegion
void test_regions(const Tree& t, const hal::fdt::FdtView& fdt) {
    uint64_t phys = 0, size = 0;
    EXPECT(hal::fdt::node_reg(fdt, t.agx, 0, phys, size) == Lookup::kOk && phys == 0x54000000u && size == 0x40000);
    EXPECT(hal::fdt::node_reg(fdt, t.agx, 1, phys, size) == Lookup::kOk && phys == 0x55000000u && size == 0x1000000);
    EXPECT(hal::fdt::node_reg(fdt, t.agx, 2, phys, size) == Lookup::kNoEntry);
    EXPECT(hal::fdt::node_reg(fdt, t.agx + 4, 0, phys, size) == Lookup::kNoNode);
    EXPECT(hal::fdt::memory_region(fdt, t.agx, 0, phys, size) == Lookup::kOk && phys == 0x80000000u && size == 0x4000);
    // Disabled regions, nodes outside /reserved-memory, deeper nodes and dangling phandles do not map
    EXPECT(hal::fdt::memory_region(fdt, t.agx, 1, phys, size) == Lookup::kNoTarget);
    EXPECT(hal::fdt::memory_region(fdt, t.agx, 2, phys, size) == Lookup::kNoTarget);
    EXPECT(hal::fdt::memory_region(fdt, t.agx, 3, phys, size) == Lookup::kNoTarget);
    EXPECT(hal::fdt::memory_region(fdt, t.agx, 4, phys, size) == Lookup::kNoTarget);
    EXPECT(hal::fdt::memory_region(fdt, t.agx, 5, phys, size) == Lookup::kNoEntry);
    EXPECT(hal::fdt::memory_region(fdt, t.dc, 0, phys, size) == Lookup::kNoProp);
}

// The kernel op on top: names, size query, short buffers and the output layout
struct Out {
    std::vector<uint8_t> buf;
    int32_t rc = 0;
};

Out request(const hal::fdt::FdtView& fdt, uint32_t node, bool phandle, const std::string& names, uint64_t entry,
            uint32_t len, const std::map<uint32_t, std::pair<uint32_t, uint32_t>>& devs = {}) {
    Out o;
    o.buf.assign(len, 0xEE);
    std::vector<char> n(names.begin(), names.end());
    n.push_back('\0');
    o.rc = hal::fdt::dt_request(fdt, node, phandle, n.data(), names.size(), entry, len,
        [&](size_t at, const void* src, size_t bytes) {
            if (at > o.buf.size() || bytes > o.buf.size() - at) return false;
            std::memcpy(o.buf.data() + at, src, bytes);
            return true;
        },
        [&](uint32_t target, abi::DtPhandleTarget& info) {
            auto it = devs.find(target);
            if (it != devs.end()) info.dev_index = it->second.first, info.kind = it->second.second;
        });
    return o;
}

void test_request(const Tree& t, const hal::fdt::FdtView& fdt) {
    using namespace std::string_literals;
    EXPECT(request(fdt, t.dc, false, "vendor,head", 0, 0).rc == 4);
    EXPECT(request(fdt, t.dc, false, "vendor,head", 0, 3).rc == abi::kErrTooBig);
    Out o = request(fdt, t.dc, false, "vendor,head", 0, 8);
    EXPECT(o.rc == 4 && abi::rd_be32(o.buf.data()) == 1 && o.buf[4] == 0xEE);
    EXPECT(request(fdt, t.dc, false, "vendor,enabled", 0, 0).rc == 0);
    EXPECT(request(fdt, t.dc, false, "/", 0, 0).rc == 15 && request(fdt, t.dc, false, "/", 0, 14).rc == abi::kErrTooBig);
    o = request(fdt, t.dc, false, "/", 0, 15);
    EXPECT(o.rc == 15 && std::string(o.buf.begin(), o.buf.end()) == "/soc/dc@4200000");
    EXPECT(request(fdt, t.root, false, "/", 0, 1).buf[0] == '/' && request(fdt, t.dc + 4, false, "/", 0, 0).rc == abi::kErrNotImpl);
    EXPECT(request(fdt, t.dc, false, "vendor,absent", 0, 0).rc == abi::kErrNoEnt);
    EXPECT(request(fdt, t.dc + 4, false, "reg", 0, 0).rc == abi::kErrNotImpl);
    EXPECT(request(fdt, t.dc, false, "vendor,head\0x"s, 0, 0).rc == abi::kErrInval);
    EXPECT(request(fdt, t.dc, false, "\0vendor,head"s, 0, 0).rc == abi::kErrInval);
    EXPECT(request(fdt, t.dc, true, "clocks\0"s, 0, 0).rc == abi::kErrInval);
    EXPECT(request(fdt, t.dc, true, "clocks\0#clock-cells\0"s, 0, 0).rc == abi::kErrInval);
    EXPECT(request(fdt, t.dc, true, "clocks\0#clock\0-cells"s, 0, 0).rc == abi::kErrInval);
    EXPECT(request(fdt, t.dc, true, "clocks\0#clock-cells"s, 1ull << 32, 0).rc == abi::kErrNoEnt);
    EXPECT(request(fdt, t.dc, true, "odd\0#gpio-cells"s, 0, 0).rc == abi::kErrInval);
    const uint32_t need = sizeof(abi::DtPhandleTarget) + 4;
    EXPECT(request(fdt, t.dc, true, "clocks\0#clock-cells"s, 1, 0).rc == static_cast<int32_t>(need));
    EXPECT(request(fdt, t.dc, true, "clocks\0#clock-cells"s, 1, need - 1).rc == abi::kErrTooBig);
    o = request(fdt, t.dc, true, "clocks\0#clock-cells"s, 1, need, {{t.car, {3, abi::kPlatformTegra}}});
    abi::DtPhandleTarget info{};
    std::memcpy(&info, o.buf.data(), sizeof(info));
    EXPECT(o.rc == static_cast<int32_t>(need) && info.mmio_phys == 0x60006000u && info.mmio_size == 0x1000 && info.dev_index == 3 &&
           info.kind == abi::kPlatformTegra && info.phandle == 4 && info.cell_count == 1);
    uint32_t cell = 0;
    std::memcpy(&cell, o.buf.data() + sizeof(info), 4);
    EXPECT(cell == 179);
    o = request(fdt, t.dc, true, "vendor,ddc-i2c-bus", 0, sizeof(info));
    std::memcpy(&info, o.buf.data(), sizeof(info));
    EXPECT(o.rc == static_cast<int32_t>(sizeof(info)) && info.mmio_phys == 0x7000c700u &&
           info.dev_index == abi::kDtNotPlatform && info.kind == 0 && info.cell_count == 0);
}

// Malformed trees: no read leaves the blob (ASan), every answer is a status
void test_malformed() {
    // Property length near 2^32: the alignment wraps to 0 and the value would pass for the FDT_END_NODE after it
    for (uint32_t len : {0xFFFFFFFFu, 0xFFFFFFFDu, 0x7FFFFFFFu, 0x1000u}) {
        Builder f;
        const uint32_t root = f.begin("");
        f.cells("first", {1});
        f.prop_raw(f.name_off("reg"), {0, 0, 0, 2}, len);
        f.end();
        Blob b(f.finish());
        hal::fdt::FdtView fdt;
        EXPECT(b.parse(fdt));
        bool reg_seen = false;
        EXPECT(!fdt.walk([&](const hal::fdt::Node& n) {
            uint64_t a = 0, sz = 0;
            reg_seen |= n.reg_data != nullptr;
            for (size_t i = 0; i < n.reg_count(); ++i) (void)n.get_reg(i, a, sz);
        }));
        EXPECT(!reg_seen);
        const uint8_t* d = nullptr;
        uint32_t n = 0;
        EXPECT(hal::fdt::node_prop(fdt, root, "reg", d, n) == Lookup::kMalformed);
        EXPECT(hal::fdt::node_prop(fdt, root, "first", d, n) == Lookup::kOk);
    }
    // Name offset past the strings block, and a name that runs to the end of the block without NUL
    {
        Builder f;
        const uint32_t root = f.begin("");
        f.prop_raw(0x7FFFFFF0u, {0, 0, 0, 1}, 4);
        f.end();
        Blob b(f.finish());
        hal::fdt::FdtView fdt;
        EXPECT(b.parse(fdt));
        const uint8_t* d = nullptr;
        uint32_t n = 0;
        EXPECT(hal::fdt::node_prop(fdt, root, "reg", d, n) == Lookup::kMalformed);
    }
    {
        Builder f;
        const uint32_t root = f.begin("");
        f.cells("abc", {1});
        f.end();
        auto v = f.finish();
        v.back() = 'x'; // "abc" loses its NUL at the end of the strings block
        Blob b(v);
        hal::fdt::FdtView fdt;
        EXPECT(b.parse(fdt));
        const uint8_t* d = nullptr;
        uint32_t n = 0;
        EXPECT(hal::fdt::node_prop(fdt, root, "abcx", d, n) == Lookup::kNoProp);
        EXPECT(hal::fdt::node_prop(fdt, root, "abc", d, n) == Lookup::kNoProp);
    }
    // Truncated structure block: the header claims less than the tree has
    {
        Tree t = make_tree();
        for (uint32_t cut : {t.dc + 4, t.dc + 20, t.dc + 64, t.i2c}) {
            auto v = t.blob;
            abi::wr_be32(v.data() + 36, cut);
            Blob b(v);
            hal::fdt::FdtView fdt;
            if (!b.parse(fdt)) continue;
            hal::fdt::PhandleTarget tg{};
            const uint8_t* d = nullptr;
            uint32_t n = 0;
            const Lookup rc = hal::fdt::node_prop(fdt, t.dc, "zero", d, n);
            EXPECT(rc == Lookup::kMalformed || rc == Lookup::kNoNode || (cut >= t.i2c && rc == Lookup::kOk));
            EXPECT(hal::fdt::node_phandle(fdt, t.dc, "vendor,ddc-i2c-bus", nullptr, 0, tg) != Lookup::kOk || cut >= t.i2c);
        }
    }
    // Strings block overlapping the structure block, unterminated node name at the end of the block
    {
        Tree t = make_tree();
        auto v = t.blob;
        abi::wr_be32(v.data() + 12, 56 + t.dc);
        Blob b(v);
        hal::fdt::FdtView fdt;
        if (b.parse(fdt)) {
            const uint8_t* d = nullptr;
            uint32_t n = 0;
            (void)hal::fdt::node_prop(fdt, t.dc, "reg", d, n);
            hal::fdt::PhandleTarget tg{};
            (void)hal::fdt::node_phandle(fdt, t.dc, "clocks", "#clock-cells", 1, tg);
        }
        EXPECT(true);
    }
    {
        Builder f;
        f.be32(hal::fdt::kTokBeginNode);
        f.st.insert(f.st.end(), {'a', 'b', 'c', 'd'});
        auto v = f.finish();
        v.resize(v.size() - 4); // drop FDT_END
        abi::wr_be32(v.data() + 4, static_cast<uint32_t>(v.size()));
        abi::wr_be32(v.data() + 12, static_cast<uint32_t>(v.size()));
        abi::wr_be32(v.data() + 36, 8);
        Blob b(v);
        hal::fdt::FdtView fdt;
        EXPECT(b.parse(fdt));
        const uint8_t* d = nullptr;
        uint32_t n = 0;
        EXPECT(hal::fdt::node_prop(fdt, 0, "reg", d, n) == Lookup::kMalformed);
    }
}

// Random corruption of the tree: every lookup on every node offset must stay inside the blob
void test_random(uint32_t rounds) {
    const Tree t = make_tree();
    const uint32_t nodes[] = {t.root, t.soc, t.dc, t.i2c, t.gpio, t.car, t.a, t.b, t.self, t.nocells, t.huge};
    const char* props[][2] = {{"clocks", "#clock-cells"}, {"vendor,hpd-gpio", "#gpio-cells"}, {"x-gpios", "#gpio-cells"},
                              {"link", nullptr}, {"vendor,ddc-i2c-bus", nullptr}, {"huge", "#gpio-cells"}};
    std::mt19937 rng(12345);
    uint32_t ok = 0;
    for (uint32_t r = 0; r < rounds; ++r) {
        auto v = t.blob;
        const uint32_t flips = 1 + rng() % 8;
        for (uint32_t i = 0; i < flips; ++i) {
            const size_t at = 40 + rng() % (v.size() - 40);
            switch (rng() % 3) {
            case 0: v[at] ^= static_cast<uint8_t>(1u << (rng() % 8)); break;
            case 1: v[at] = static_cast<uint8_t>(rng()); break;
            default:
                if (at + 4 <= v.size()) abi::wr_be32(v.data() + (at & ~size_t{3}), rng() % 3 ? rng() : 0xFFFFFFFFu);
            }
        }
        Blob b(v);
        hal::fdt::FdtView fdt;
        if (!b.parse(fdt)) continue;
        (void)fdt.walk([](const hal::fdt::Node& n) {
            uint64_t a = 0, s = 0;
            (void)n.get_reg_phys(0, a, s);
        });
        for (uint32_t node : nodes) {
            for (auto& p : props) {
                hal::fdt::PhandleTarget tg{};
                for (uint32_t e = 0; e < 3; ++e)
                    if (hal::fdt::node_phandle(fdt, node, p[0], p[1], e, tg) == Lookup::kOk) ++ok;
            }
        }
    }
    std::printf("random: %u rounds, %u lookups found a target\n", rounds, ok);
    EXPECT(ok > 0);
}

// User helper over the fake kernel, which answers through dt_request like the kernel does
const hal::fdt::FdtView* g_fdt = nullptr;
std::vector<std::pair<uint32_t, uint32_t>> g_devs; // fdt node + 1, kind
uint32_t g_size_queries = 0;

void test_user(const Tree& t, const hal::fdt::FdtView& fdt) {
    g_fdt = &fdt;
    g_devs = {{t.dc + 1, abi::kPlatformTegra}, {0, abi::kPlatformTegra}, {t.car + 1, abi::kPlatformTegra}};
    fake::handler = [](const abi::Sqe& q, int32_t& r) {
        if (q.opcode != uint8_t(abi::OpCode::kDevMap) ||
            (q.op_flags != abi::kDevMapDtProp && q.op_flags != abi::kDevMapDtPhandle)) return false;
        if (q.aux[0] >= g_devs.size()) return r = abi::kErrNoEnt, true;
        if (q.aux[2] == 0 || q.aux[2] >= abi::kDtNamesMax) return r = abi::kErrInval, true;
        if (!g_devs[q.aux[0]].first) return r = abi::kErrNotImpl, true;
        std::vector<char> names(reinterpret_cast<const char*>(q.aux[1]), reinterpret_cast<const char*>(q.aux[1]) + q.aux[2]);
        names.push_back('\0');
        g_size_queries += q.len == 0;
        auto* out = reinterpret_cast<uint8_t*>(static_cast<uintptr_t>(q.addr));
        r = hal::fdt::dt_request(*g_fdt, g_devs[q.aux[0]].first - 1, q.op_flags == abi::kDevMapDtPhandle, names.data(),
            q.aux[2], q.offset, q.len,
            [&](size_t at, const void* src, size_t n) { return std::memcpy(out + at, src, n), true; },
            [](uint32_t node, abi::DtPhandleTarget& info) {
                for (uint32_t i = 0; i < g_devs.size(); ++i)
                    if (g_devs[i].first == node + 1) return void(info.dev_index = i), void(info.kind = g_devs[i].second);
            });
        return true;
    };
    static abi::IoRing ring_store{};
    usr::ring_init(ring_store);
    abi::IoRing* ring = &ring_store;
    usr::Vec<uint8_t> v;
    EXPECT(usr::dt_prop(*ring, 0, "compatible", v) == 10 && v.size() == 10 && std::memcmp(v.data(), "vendor,dc", 10) == 0);
    EXPECT(usr::dt_prop(*ring, 0, "vendor,enabled", v) == 0 && v.empty());
    EXPECT(usr::dt_prop(*ring, 0, "vendor,absent", v) == abi::kErrNoEnt);
    EXPECT(usr::dt_prop(*ring, 1, "compatible", v) == abi::kErrNotImpl);
    EXPECT(usr::dt_prop(*ring, 9, "compatible", v) == abi::kErrNoEnt);
    uint32_t head = 0;
    EXPECT(usr::dt_prop_u32(*ring, 0, "vendor,head", head) && head == 1);
    EXPECT(!usr::dt_prop_u32(*ring, 0, "vendor,enabled", head));
    abi::DtPhandleTarget tg{};
    usr::Vec<uint32_t> cells;
    EXPECT(usr::dt_phandle(*ring, 0, "vendor,hpd-gpio", "#gpio-cells", 0, tg, cells) > 0);
    EXPECT(tg.mmio_phys == 0x6000d000u && tg.dev_index == abi::kDtNotPlatform && cells.size() == 2 && cells[0] == 111);
    EXPECT(usr::dt_phandle(*ring, 0, "clocks", "#clock-cells", 0, tg, cells) > 0);
    EXPECT(tg.dev_index == 2 && tg.kind == abi::kPlatformTegra && tg.mmio_phys == 0x60006000u && cells.size() == 1 &&
           cells[0] == 27);
    EXPECT(usr::dt_phandle(*ring, 0, "vendor,ddc-i2c-bus", nullptr, 0, tg, cells) > 0);
    EXPECT(tg.mmio_phys == 0x7000c700u && cells.empty());
    EXPECT(usr::dt_phandle(*ring, 0, "clocks", "#clock-cells", 5, tg, cells) == abi::kErrNoEnt);
    // A long property: the helper sizes its buffer from the kernel's answer
    std::string long_name(abi::kDtNamesMax, 'x');
    EXPECT(usr::dt_prop(*ring, 0, long_name.c_str(), v) == abi::kErrInval);
    EXPECT(g_size_queries > 0);
    g_devs.push_back({t.agx + 1, abi::kPlatformAppleAgx});
    const uint32_t agx = static_cast<uint32_t>(g_devs.size() - 1);
    EXPECT(usr::dt_name_index(*ring, agx, "reg-names", "sgx") == 1);
    EXPECT(usr::dt_name_index(*ring, agx, "reg-names", "asc") == 0);
    EXPECT(usr::dt_name_index(*ring, agx, "reg-names", "as") == -1);
    EXPECT(usr::dt_name_index(*ring, agx, "memory-region-names", "car") == 2);
    EXPECT(usr::dt_name_index(*ring, agx, "memory-region-names", "globals") == -1);
    EXPECT(usr::dt_name_index(*ring, 0, "reg-names", "sgx") == -1);
    fake::handler = nullptr;
}

} // namespace

// AIC lines of Apple platform devices: AIC cells and die stride, the GPU with its mailbox's "recv-not-empty"
struct AicCase {
    uint32_t cells = 3, stride = 1024, nr_irq = 896, nr_dies = 2;
    bool fiq = false, gpu_line = false, other_parent = false, unterminated = false, partial = false;
    std::vector<const char*> names{"send-empty", "send-not-empty", "recv-empty", "recv-not-empty"};
};

std::vector<uint8_t> aic_tree(const AicCase& c) {
    Builder f;
    f.begin("");
    f.cells("#address-cells", {2});
    f.cells("#size-cells", {2});
    f.cells("interrupt-parent", {1});
    f.begin("interrupt-controller@23b100000");
    f.str("compatible", c.cells == 4 ? "apple,aic2" : "apple,aic");
    f.cells("reg", {2, 0x3b100000, 0, 0x8000});
    f.cells("#interrupt-cells", {c.cells});
    f.cells("phandle", {1});
    f.end();
    f.begin("gpu@206400000");
    f.str("compatible", "apple,agx-t8103");
    f.cells("reg", {2, 0x06400000, 0, 0x40000});
    f.cells("mboxes", {2});
    if (c.gpu_line && c.cells == 4) f.cells("interrupts", {0, 0, 100, 4});
    else if (c.gpu_line) f.cells("interrupts", {0, 100, 4});
    f.end();
    f.begin("mbox@206408000");
    f.str("compatible", "apple,asc-mailbox-v4");
    f.cells("reg", {2, 0x06408000, 0, 0x4000});
    if (c.other_parent) f.cells("interrupt-parent", {3});
    const uint32_t t = c.fiq ? 1u : 0u;
    if (c.cells == 4) f.cells("interrupts", {0, 0, 575, 4, 0, 0, 576, 4, t, 1, 577, 4, 0, 1, 578, 4});
    else if (c.partial) f.cells("interrupts", {0, 575, 4, 0, 576, 4, t, 577, 4, 0, 578, 4, 0, 600}); // cut spec
    else f.cells("interrupts", {0, 575, 4, 0, 576, 4, t, 577, 4, 0, 578, 4});
    std::vector<uint8_t> v;
    for (const char* n : c.names) v.insert(v.end(), n, n + std::strlen(n) + 1);
    if (c.unterminated) v.pop_back();
    f.prop("interrupt-names", v);
    f.cells("phandle", {2});
    f.end();
    f.begin("gpio@23c100000");
    f.str("compatible", "apple,pinctrl");
    f.cells("phandle", {3});
    f.end();
    f.end();
    return f.finish();
}

void aic_case(const AicCase& c, hal::IrqId gpu, hal::IrqId mbox, int line) {
    Blob b(aic_tree(c));
    hal::fdt::FdtView fdt;
    fake::check(b.parse(fdt), "aic tree", line);
    auto p = std::make_unique<apple_silicon::PlatformInfo>();
    apple_silicon::discover_platform(fdt, *p);
    hal::apple::AppleAic ic;
    ic.max_irq = c.stride, ic.nr_irq = c.nr_irq, ic.nr_dies = c.nr_dies;
    apple_silicon::resolve_aic_irqs(fdt, *p, ic);
    hal::IrqId g = ~0u, m = ~0u;
    for (size_t i = 0; i < p->device_count; ++i) {
        if (p->devices[i].kind == abi::kPlatformAppleAgx) g = p->devices[i].irq;
        if (p->devices[i].kind == abi::kPlatformAppleMbox) m = p->devices[i].irq;
    }
    fake::check(g == gpu, "gpu line", line);
    fake::check(m == mbox, "mailbox line", line);
}

void test_aic_irqs() {
    aic_case({}, 578, 575, __LINE__);
    aic_case({.cells = 4}, 1024 + 578, 575, __LINE__);
    aic_case({.cells = 4, .stride = 600, .nr_irq = 590}, 600 + 578, 575, __LINE__);
    aic_case({.stride = 576, .nr_irq = 576}, 0, 575, __LINE__); // the AIC keeps nr_irq <= max_irq
    aic_case({.nr_irq = 578}, 0, 575, __LINE__);                // beyond the die's lines
    aic_case({.cells = 4, .nr_dies = 1}, 0, 575, __LINE__);     // a die the AIC does not have
    aic_case({.gpu_line = true}, 578, 575, __LINE__);
    aic_case({.gpu_line = true, .other_parent = true}, 0, 0, __LINE__); // only the mailbox line
    aic_case({.unterminated = true}, 0, 575, __LINE__);
    aic_case({.partial = true, .names = {"send-empty", "send-not-empty", "recv-empty", "x", "recv-not-empty"}}, 0, 575,
             __LINE__);
    aic_case({.other_parent = true}, 0, 0, __LINE__);
    const std::vector<const char*> swapped{"send-empty", "send-not-empty", "recv-not-empty", "recv-empty"};
    aic_case({.names = swapped}, 577, 575, __LINE__);
    aic_case({.cells = 4, .fiq = true, .names = swapped}, 0, 575, __LINE__);
    aic_case({.names = {"send-empty", "send-not-empty", "recv-empty"}}, 0, 575, __LINE__);
    aic_case({.cells = 2}, 0, 0, __LINE__);
}

// The bank and line of the controller of the Raspberry Pi 0 to 3, also where the property has the length of GIC ones
void test_bcm2835_irqs() {
    for (const char* ctl : {"brcm,bcm2835-armctrl-ic", "brcm,bcm2836-armctrl-ic", "arm,gic-400"}) {
        const bool bcm = ctl[0] == 'b';
        Builder b;
        b.begin("");
        b.cells("interrupt-parent", {7});
        const auto dev = [&](const char* name, std::initializer_list<uint32_t> irqs) {
            b.begin(name);
            b.cells("interrupts", irqs);
            b.end();
        };
        dev("usb", {1, 9});
        dev("uart", {2, 25});
        dev("mailbox", {0, 1});
        dev("dma", {1, 16, 1, 17, 1, 18});
        dev("wrong", {3, 1});
        b.begin("intc");
        b.str("compatible", ctl);
        b.cells("phandle", {7});
        b.end();
        b.end();
        Blob blob(b.finish());
        hal::fdt::FdtView fdt;
        EXPECT(blob.parse(fdt));
        std::map<std::string, uint32_t> got;
        fdt.walk([&](const hal::fdt::Node& n) {
            uint32_t irq = 0;
            if (n.first_irq(irq)) got[n.name] = irq;
        });
        EXPECT(!bcm || (got["usb"] == 9 && got["uart"] == 57 && got["mailbox"] == 65 && got["dma"] == 16 && !got.count("wrong")));
        EXPECT(bcm || got["dma"] == 32);
    }
}

int main(int argc, char** argv) {
    const Tree t = make_tree();
    Blob b(t.blob);
    hal::fdt::FdtView fdt;
    EXPECT(b.parse(fdt));
    test_walk_offsets(t, fdt);
    test_deep_paths();
    test_crafted();
    test_node_prop(t, fdt);
    test_phandle(t, fdt);
    test_regions(t, fdt);
    test_request(t, fdt);
    test_malformed();
    test_user(t, fdt);
    test_aic_irqs();
    test_bcm2835_irqs();
    test_random(argc > 1 ? static_cast<uint32_t>(std::strtoul(argv[1], nullptr, 0)) : 20000u);
    return fake::result("fdt_lookup_test");
}
