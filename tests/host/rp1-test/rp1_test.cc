// The way from the BCM2712 to the RP1 against a model: resets, link, windows, addresses, message interrupts, clocks and pins
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "hal/aarch64/raspi/bcm2712.h"

namespace {

unsigned g_checks = 0, g_failed = 0;
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(std::printf("line %d: %s\n", __LINE__, #c))))

using namespace raspi::bcm2712;
constexpr uint64_t kNowhere = ~0ull;

// The BCM2712 with a chip at one of its root ports
struct Model {
    std::map<uint64_t, uint32_t> soc;           // by physical address
    std::map<uint32_t, uint32_t> cfg, chip;     // of the RP1: configuration space, peripherals by offset
    std::vector<uint32_t> table = std::vector<uint32_t>(64 * 4, 0xDEADBEEF);
    std::vector<std::string> errors;
    uint64_t rc, now = 0, perst_at = 0;
    uint32_t reset_bit;
    bool in_reset = true, calibrated = false, present = true, firmware = true, pll_dead = false;
    std::map<uint32_t, uint32_t> phy;
    uint32_t phy_reg = 0;
    std::vector<uint32_t> level_raised;

    explicit Model(bool external = false) : rc(external ? kPcieExternal : kPcieRp1), reset_bit(external ? 43 % 32 : 44 % 32) {
        cfg[0] = 0x00011DE4, cfg[4] = 0x00100000, cfg[0x34] = 0x40, cfg[0x40] = 0xB001, cfg[0xB0] = 0x003C0011, cfg[0xB4] = 0, cfg[0xB8] = 0x2000;
        soc[rc + 0x4304] = 1u << 27, soc[rc + 0x4DC] = 0x00000013, soc[rc + 0x188] = 0xC, soc[rc + 0x184C] = 0xFF;
        chip[0x20000] = 1u << 31 | 2u, chip[0x20008] = 20, chip[0x20014] = 1u << 31 | 1u << 16 | 0x1300, chip[0x18064] = 0x40, chip[0x18134] = 0x20;
    }
    void fail(const std::string& s) { errors.push_back(s); }
    uint32_t reg(uint32_t off) { return soc[rc + off]; }
    bool link() { return present && !in_reset && calibrated && (reg(0x4064) & 4u) && phy[0x1E] == 7 && now >= perst_at + 120000; }

    uint32_t bar_mask(uint32_t off) const { return off == 0x10 ? ~0x3FFFu : off == 0x14 ? (firmware ? ~0x3FFFFFu : ~0xFFFFu) : off == 0x18 ? ~0xFFFFu : 0; }
    // An address on the bus behind the bridge
    uint32_t* chip_at(uint64_t bus) {
        const uint32_t w = reg(0x20);
        const uint64_t first = uint64_t{w & 0xFFF0u} << 16, last = uint64_t{w & 0xFFF00000u} | 0xFFFFFu;
        if (!(reg(4) & 2u) || !(cfg[4] & 2u) || bus < first || bus > last) return nullptr;
        if (bus - cfg[0x14] < 0x400000u) {
            uint32_t off = uint32_t(bus - cfg[0x14]);
            return &chip[off];
        }
        if (bus - cfg[0x10] < 0x4000u) return bus - cfg[0x10] < 0x400 ? &table[(bus - cfg[0x10]) / 4] : nullptr;
        return nullptr;
    }
    uint64_t outbound(uint64_t pa) {
        const uint32_t bl = reg(0x4070);
        const uint64_t first = (uint64_t{reg(0x4080) & 0xFFu} << 12 | (bl >> 4 & 0xFFFu)) << 20;
        const uint64_t last = ((uint64_t{reg(0x4084) & 0xFFu} << 12 | bl >> 20) << 20) | 0xFFFFFu;
        if (!link() || pa < first || pa > last) return kNowhere;
        return (uint64_t{reg(0x4010)} << 32 | reg(0x400C)) + (pa - first);
    }
    // Where a bus master's access ends up in the SoC
    uint64_t inbound(uint64_t bus) {
        if (!(cfg[4] & 4u) || !(reg(0x4008) & 0x1000u)) return kNowhere;
        for (uint32_t n = 1; n <= 10; ++n) {
            const uint32_t bar = n < 4 ? 0x402C + (n - 1) * 8 : 0x40D4 + (n - 4) * 8, map = n < 4 ? 0x40AC + (n - 1) * 8 : 0x410C + (n - 4) * 8;
            const uint32_t code = reg(bar) & 0x1Fu;
            if (!code || !(reg(map) & 1u)) continue;
            const uint64_t size = 1ull << (code >= 0x1C ? code - 0x1C + 12 : code + 15), base = uint64_t{reg(bar + 4)} << 32 | (reg(bar) & ~0x1Fu);
            if (base % size) fail("window not aligned");
            if (bus - base < size) return (uint64_t{reg(map + 4)} << 32 | (reg(map) & ~0xFFFu)) + (bus - base);
        }
        return kNowhere;
    }
    // Shared interrupt of the GIC that a line of the RP1 becomes, or -1
    int raise(uint32_t n) {
        if (!(chip[0x108008 + n * 4] & 1u) || !(cfg[0xB0] >> 31) || (table[n * 4 + 3] & 1u)) return -1;
        const uint64_t at = inbound(uint64_t{table[n * 4 + 1]} << 32 | table[n * 4]);
        const uint32_t v = table[n * 4 + 2], half = v / 32 * 0x10;
        if (at != kMip0 || v >= 64) return -1;
        const uint32_t bit = 1u << v % 32;
        if ((soc[kMip0 + 0x40 + half] & bit) || !(soc[kMip0 + 0x20 + half] & bit) || !(soc[kMip0 + 0x60 + half] & bit)) return -1;
        return int(128 + v);
    }

    uint32_t read(uint64_t pa) {
        if (pa == kRescal + 8) return soc[kRescal] & 1u;
        if (pa >= rc && pa < rc + 0x9310) {
            const uint32_t off = uint32_t(pa - rc);
            if (in_reset) return fail("root port read in reset"), ~0u;
            if (off == 0x4068) return 0x80u | (link() ? 0x30u : 0);
            if (off == 0x1104) return soc[pa] & ~(1u << 31);
            if (off >= 0x8000 && off < 0x9000) {
                if (!link() || reg(0x9000) != 1u << 20) return ~0u;
                return cfg[off - 0x8000];
            }
        } else if (pa >= 0x1F00000000u && pa < 0x2000000000u) {
            const uint64_t bus = outbound(pa);
            uint32_t* const at = bus == kNowhere ? nullptr : chip_at(bus);
            return at ? *at : (fail("read of nothing"), ~0u);
        }
        return soc[pa];
    }
    void write(uint64_t pa, uint32_t v) {
        if (pa == kRescal && (soc[pa] & 1u) && !(v & 1u)) calibrated = true;
        if (pa == kResets + 0x18 && v & 1u << reset_bit) in_reset = true;
        if (pa == kResets + 0x18 + 4 && v & 1u << reset_bit) in_reset = false;
        if (pa >= rc && pa < rc + 0x9310) {
            const uint32_t off = uint32_t(pa - rc);
            if (in_reset) return fail("root port written in reset");
            if (off == 0x1100) phy_reg = v;
            if (off == 0x1104) phy[phy_reg & 0xFFFFu] = v & 0xFFFFu;
            if (off == 0x4064 && (v & 4u) && !(soc[pa] & 4u)) perst_at = now;
            if (off >= 0x8000 && off < 0x9000) {
                if (!link() || reg(0x9000) != 1u << 20) return;
                const uint32_t r = off - 0x8000;
                if (r >= 0x10 && r < 0x28) v &= bar_mask(r);
                if (r == 4) v |= cfg[4] & 0xFFFF0000u;
                cfg[r] = v;
                return;
            }
        } else if (pa >= 0x1F00000000u && pa < 0x2000000000u) {
            const uint64_t bus = outbound(pa);
            if (bus == kNowhere || !chip_at(bus)) return fail("write to nothing");
            const uint32_t off = uint32_t(bus - cfg[0x14]);
            const auto alias = [&](uint32_t first, uint32_t last, uint32_t set, uint32_t clear) {
                if (off < first || off >= last) return false;
                const uint32_t kind = off & (set | clear);
                if (kind != set && kind != clear) return false;
                uint32_t& r = chip[off & ~(set | clear)];
                r = kind == clear ? r & ~v : r | v;
                return true;
            };
            if (alias(0x108000, 0x108000 + 0x1000, 0x800, 0xC00)) {
                const uint32_t n = ((off & 0x3FFu) - 8u) / 4u;
                uint32_t& r = chip[off & ~0xC00u];
                if (r & 4u) r &= ~4u, level_raised.push_back(n); // acknowledged
                return;
            }
            for (uint32_t bank = 0; bank < 3; ++bank)
                if (alias(0xE0000 + bank * 0x4000, 0xE4000 + bank * 0x4000, 0x2000, 0x3000)) return;
            if (off == 0x20004) chip[0x20000] = v == 0x3F || pll_dead ? 2u : chip[0x20000] | 1u << 31;
            *chip_at(bus) = v;
            return;
        }
        soc[pa] = v;
    }
};

Model* g_model = nullptr;
struct Io {
    uint32_t rd(uint64_t pa) const { return g_model->read(pa); }
    void wr(uint64_t pa, uint32_t v) const { g_model->write(pa, v); }
    void wait_us(uint32_t us) const { g_model->now += us; }
};

struct Rig {
    Model m;
    Pcie<Io> rc;
    Rp1<Io> rp1;
    explicit Rig(bool external = false) : m(external) { g_model = &m; }
    bool start() { return start_rp1(rc, rp1); }
    ~Rig() {
        for (const std::string& e : m.errors) std::printf("model: %s\n", e.c_str());
        CHECK(m.errors.empty());
    }
};

void test_start() {
    Rig r;
    CHECK(rescal(Io{}) && r.start() && r.rc.link_up);
    CHECK((r.m.reg(0x4DC) & 0x1FFu) == 0x42u && (r.m.reg(0xDC) & 0xFu) == 2u && (r.m.reg(0x43C) & 0xFFFFFFu) == 0x060400u);
    CHECK(!(r.m.reg(0x188) & 0xCu) && r.m.phy[0x1F] == 0x1600 && (r.m.reg(0x184C) & 0xFFu) == 0x12u);
    CHECK((r.m.reg(0x4008) & 0x303480u) == 0x203480u && !(r.m.reg(0x4304) & 1u << 27));
    CHECK(r.rc.cfg_read32(1, 0, 0, 0) == 0x00011DE4u && r.rc.cfg_read32(1, 1, 0, 0) == ~0u && r.rc.cfg_read32(2, 0, 0, 0) == ~0u);
    // Memory is reached at every address, from the first byte to the last of 16 GiB
    CHECK(r.m.inbound(Rp1<Io>::kDmaBase) == 0 && r.m.inbound(Rp1<Io>::kDmaBase + 0x3FFFFFFFFu) == 0x3FFFFFFFFu);
    CHECK(r.m.inbound(0x1000) == kNowhere);
}

void test_interrupts() {
    Rig r;
    CHECK(rescal(Io{}) && r.start());
    CHECK(r.m.raise(6) == -1);
    for (uint32_t n = 0; n < 61; ++n) {
        r.rp1.unmask(n, n % 2);
        CHECK(r.m.raise(n) == int(128 + n));
        CHECK((r.m.chip[0x108008 + n * 4] & 8u) == (n % 2 ? 8u : 0u));
    }
    CHECK(r.m.level_raised.size() == 30 && r.m.level_raised[3] == 7); // level: a second message if still active
}

void test_external() {
    {
        Rig r(true);
        CHECK(rescal(Io{}) && start_external(r.rc) && r.rc.link_up);
        CHECK(r.rc.cfg_read32(1, 0, 0, 0) == 0x00011DE4u && (r.m.reg(0x4DC) & 0x1F0u) == 0x10u);
        r.rc.cfg_write32(1, 0, 0, 4, 6);
        // RAM as the CPU has it, the window where the BARs go, message n of the second converter
        CHECK(r.m.inbound(0x1234) == 0x1234 && r.m.inbound(0x3FFFFFFFFu) == 0x3FFFFFFFFu && r.m.inbound(kMsiTarget) == kMip1);
        CHECK(r.m.outbound(0x1BF8000000u) == 0xF8000000u && r.m.outbound(0x1BFBFFFFFFu) == 0xFBFFFFFFu && r.m.outbound(0x1BFC000000u) == kNowhere);
        CHECK((r.m.reg(0x20) & 0xFFF0FFF0u) == 0xFBF0F800u && r.m.soc[kMip1 + 0x20] == ~0u && !r.m.soc[kMip1 + 0x40]);
        ExternalMsi msi;
        uint32_t spi = 0, message = 0, seen = 0;
        while (msi.alloc(spi, message)) {
            CHECK(ExternalMsi::owns(spi) && message == spi - 239 && spi != 249 && spi != 250); // these two are of the V3D
            seen |= 1u << (spi - 247);
        }
        CHECK(seen == 0xF2u);
        msi.release(252);
        CHECK(msi.alloc(spi, message) && spi == 252 && !msi.alloc(spi, message));
    }
    Rig r(true);
    r.m.present = false;
    CHECK(rescal(Io{}) && !start_external(r.rc) && r.rc.cfg_read32(0, 0, 0, 0) == ~0u);
}

void test_clocks() {
    for (const bool running : {true, false}) {
        Rig r;
        if (!running) r.m.chip[0x20000] = 0, r.m.chip[0x20008] = 0;
        CHECK(rescal(Io{}) && r.start());
        CHECK(r.rp1.start_clocks());
        CHECK(r.m.chip[0x20008] == 20 && (r.m.chip[0x20014] & 0x11F00u) == 0x800u);
        CHECK(r.m.chip[0x18064] == 0x800u && r.m.chip[0x18068] == 1 && r.m.chip[0x18134] == 0x800u && r.m.chip[0x18138] == 1);
        if (!running) CHECK((r.m.chip[0x20010] & 0x77000u) == 0x51000u && (r.m.chip[0x18014] & 3u) == 2u);
    }
    Rig r;
    r.m.chip[0x20000] = 0, r.m.pll_dead = true;
    CHECK(rescal(Io{}) && r.start() && !r.rp1.start_clocks());
}

void test_pins() {
    Rig r;
    CHECK(rescal(Io{}) && r.start());
    r.m.chip[0xD4024] = 0xF09F, r.m.chip[0xF4014] = 0x96;
    r.rp1.drive(32, false);
    CHECK(r.m.chip[0xD4024] == 0x0085 && r.m.chip[0xE4004] == 1u << 4 && !(r.m.chip[0xE4000] & 1u << 4) && r.m.chip[0xF4014] == 0x52);
    r.rp1.drive(32, true);
    CHECK(r.m.chip[0xE4000] == 1u << 4);
    r.rp1.function(42, 2, 0);
    CHECK((r.m.chip[0xD8044] & 0x1Fu) == 2 && r.m.chip[0xF8024] == 0x40);
    r.rp1.function(2, 3, 2);
    CHECK((r.m.chip[0xD0014] & 0x1Fu) == 3 && r.m.chip[0xF000C] == 0x48);
}

void test_soc_pins() {
    constexpr uint64_t kCfg = 0x1000FFF400u;
    // Register and bit of the function and the pull, by hand from the tables of Linux
    constexpr struct { bool d0; uint32_t reg, mask, want; } kWant[] = {
        {false, 0x0C, 0xFFFFFFFF, 0x44004443}, {false, 0x10, 0x0000FFFF, 0x00003434}, {false, 0x24, 0x03FFFFFC, 2u << 4 | 2u << 8 | 0x2AAu << 16},
        {true, 0x08, 0xFFFFFFFF, 0x11004444},  {true, 0x0C, 0x0000FFFF, 0x00001111}, {true, 0x14, 0x3FFFF000, 2u << 14 | 2u << 18 | 2u << 26 | 2u << 28},
        {true, 0x18, 0x0000003F, 0x2A}};
    for (const auto& w : kWant) {
        Rig r;
        for (uint32_t i = 0; i < 0x30; i += 4) r.m.soc[kPinctrl + i] = 0x5A5A5A5A;
        wireless_pins(Io{}, w.d0);
        const uint32_t v = r.m.soc[kPinctrl + w.reg];
        CHECK((v & w.mask) == w.want && (v & ~w.mask) == (0x5A5A5A5Au & ~w.mask));
    }
    Rig r;
    r.m.soc[kGioAon + 4] = 0x1E, r.m.soc[kGioAon + 8] = ~0u;
    gio_drive(Io{}, kGioAon, 3, false);
    gio_drive(Io{}, kGioAon, 5, true);
    CHECK(r.m.soc[kGioAon + 4] == 0x36 && r.m.soc[kGioAon + 8] == ~0x28u);
    r.m.soc[kCfg] = 0x40000011;
    force_card(Io{}, kCfg);
    CHECK(r.m.soc[kCfg] == 0x80000011);
    gio_drive(Io{}, kGio, 33, true);
    CHECK(r.m.soc[kGio + 0x24] == 2);
}

void test_failures() {
    {
        Rig r;
        r.m.present = false;
        CHECK(rescal(Io{}) && !r.start() && !r.rc.link_up && r.rc.cfg_read32(1, 0, 0, 0) == ~0u);
    }
    {
        Rig r;
        r.m.firmware = false;
        CHECK(rescal(Io{}) && !r.start());
    }
}

} // namespace

int main() {
    test_start();
    test_interrupts();
    test_external();
    test_clocks();
    test_pins();
    test_soc_pins();
    test_failures();
    std::printf("rp1_test: %u checks, %u failed\n", g_checks, g_failed);
    return g_failed != 0;
}
