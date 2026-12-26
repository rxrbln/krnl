// CI20: clocks, PHY, resets and VBUS of the USB ports against a model of the CGU and GPIO
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include <cstdio>
#include <map>
#include <string>
#include <vector>

#include "hal/hal.h"
#include "hal/common/percpu.h"

// In place of mips_hal.h, whose instructions no host can assemble
namespace mips_hal {
constexpr uintptr_t kKseg0Base = 0x80000000u;
constexpr uint32_t kPageSize = 4096;
std::string g_log;
void print(const char* s) { g_log += s; }
} // namespace mips_hal

#define CI20_HOST_TEST
#include "hal/mips/ci20/usb.h"

namespace {

int g_checks = 0, g_failed = 0;
#define CHECK(c) (++g_checks, (c) ? void() : (++g_failed, void(std::printf("line %d: %s\n", __LINE__, #c))))

constexpr uint32_t kPcrDefault = 0x409919B8u, kPcr1Default = 0x0CC23370u, kOpcrDefault = 0x15C0u & ~0xC0u; // programming manual 18.2.2

struct Event {
    std::string what;
    uint64_t us;
};

struct Board {
    std::map<uint32_t, uint32_t> regs, latch;
    std::vector<Event> events;
    std::vector<std::string> errors;
    uint64_t ticks = 0xFFFFFF00u, busy_until = 0;
    bool settles = true;

    Board(uint32_t mpll_m, uint32_t apll_m) {
        using namespace ci20;
        regs[kCguBase + kCguClockControl] = kSclkAApll << 30;
        if (mpll_m) regs[kCguBase + kCguMpll] = (mpll_m - 1u) << 19 | kPllEnable;
        if (apll_m) regs[kCguBase + kCguApll] = (apll_m - 1u) << 19 | kPllEnable;
        regs[kCguBase + kCguClkgr0] = regs[kCguBase + kCguClkgr1] = 0xFFFFFFFFu;
        regs[kCguBase + kCguUsbpcr] = kPcrDefault | 1u << 21; // and the analog blocks off, as Linux leaves them
        regs[kCguBase + kCguUsbpcr1] = kPcr1Default;
        regs[kCguBase + kCguOpcr] = kOpcrDefault;
        regs[kCguBase + kCguSrbc] = 0x00001000u;
        regs[kCguBase + kCguUhcCdr] = 2u << 30 | 7u; // the EPLL, which does not run
    }
    uint32_t cgu(uint32_t reg) { return regs[ci20::kCguBase + reg]; }
    void event(const std::string& what) { events.push_back({what, ticks / 3u}); }
    int at(const std::string& what) const {
        for (size_t i = 0; i < events.size(); ++i) if (events[i].what == what) return int(i);
        return -1;
    }
    uint64_t between(const std::string& a, const std::string& b) const {
        const int i = at(a), j = at(b);
        return i < 0 || j < i ? 0 : events[size_t(j)].us - events[size_t(i)].us;
    }
    bool vbus() const {
        const auto v = [&](uint32_t reg) {
            const auto it = latch.find(5u << 8 | reg);
            return it != latch.end() && (it->second >> 15 & 1u);
        };
        return !v(ci20::kGpioInt) && v(ci20::kGpioMsk) && !v(ci20::kGpioPat1) && v(ci20::kGpioPat0);
    }
    bool clocked() {
        const uint32_t c = cgu(ci20::kCguUhcCdr);
        return !(c & 1u << 27) && !(cgu(ci20::kCguClkgr0) & 1u << 24);
    }

    uint32_t read(uint32_t a) {
        using namespace ci20;
        ++ticks;
        if (a == kTcuBase + kOstCntl) return ticks += 30, uint32_t(ticks);
        if (a == kTcuBase + kOstCnth) return uint32_t(ticks >> 32);
        if (a == kCguBase + kCguUhcCdr) return regs[a] | (ticks < busy_until || !settles ? 1u << 28 : 0u);
        return regs[a];
    }

    void write(uint32_t a, uint32_t v) {
        using namespace ci20;
        ++ticks;
        if (a >= kGpioBase && a < kGpioBase + kGpioPorts * 0x100u) {
            const uint32_t off = a - kGpioBase, how = off & 0xFu;
            if (off >> 8 != 5u || v != 1u << 15) errors.push_back("another pin");
            const bool was = vbus();
            uint32_t& l = latch[off & ~0xFu];
            l = how == kGpioSet ? l | v : l & ~v;
            if (vbus() != was) event(was ? "vbus off" : "vbus");
            return;
        }
        const uint32_t reg = a - kCguBase, old = regs[a], on = v & ~old, off = old & ~v;
        regs[a] = v;
        if (reg == kCguUsbpcr) {
            if (on & 1u << 22) event("phy reset");
            if (off & 1u << 22) event("phy runs");
            if ((on | off) & ~(1u << 22) && at("phy reset") >= 0) errors.push_back("PHY mode changed after the reset began");
        } else if (reg == kCguUsbpcr1) {
            if (at("phy reset") >= 0) errors.push_back("reference clock changed after the reset began");
        } else if (reg == kCguOpcr) {
            if ((v & 0xC0u) == 0xC0u) event("ports awake");
        } else if (reg == kCguUhcCdr) {
            if (!(v & 1u << 29)) errors.push_back("UHC divider written without CE");
            if (((v ^ old) >> 30 || ((v ^ old) & 0xFFu)) && !(old & 1u << 27)) errors.push_back("UHC source changed while it runs");
            if (v & 1u << 28) v &= ~(1u << 28), regs[a] = v;
            if (off & 1u << 27) event("uhc clock");
            busy_until = ticks + 200;
        } else if (reg == kCguSrbc) {
            if ((on | off) & ~(1u << 14)) errors.push_back("reset of another part");
            if (on) event("uhc reset");
            if (on && (!clocked() || ticks < busy_until)) errors.push_back("reset of the UHC without its clock");
            if (off) event("uhc runs");
        } else if (reg == kCguClkgr0 || reg == kCguClkgr1) {
            event("gates");
        } else if (reg != kCguUsbrdt && reg != kCguUsbvbfil) {
            errors.push_back("another register of the CGU");
        }
    }
};
Board* g_board = nullptr;

void sequence(uint32_t mpll_m, uint32_t apll_m, uint32_t want_cdr) {
    Board b(mpll_m, apll_m);
    g_board = &b;
    mips_hal::g_log.clear();
    const uint32_t before = ci20::g_devices.count();
    ci20::add_usb();
    for (const std::string& e : b.errors) std::printf("model: %s\n", e.c_str());
    CHECK(b.errors.empty() && mips_hal::g_log.empty());

    CHECK(b.at("gates") == 0 && b.at("ports awake") < b.at("phy runs") && b.at("phy reset") < b.at("phy runs"));
    CHECK(b.at("phy runs") < b.at("uhc reset") && b.at("uhc clock") < b.at("uhc reset") && b.at("uhc runs") < b.at("vbus"));
    CHECK(b.between("phy reset", "phy runs") >= 30u && b.between("phy runs", "uhc reset") >= 300u);
    CHECK(b.between("uhc reset", "uhc runs") >= 300u && b.between("uhc runs", "vbus") >= 300u);
    CHECK(b.vbus());

    CHECK(b.cgu(0x20u) == ~(1u << 24 | 1u << 2) && b.cgu(0x28u) == ~(1u << 8));
    CHECK((b.cgu(0x6Cu) & ~(1u << 28)) == (want_cdr | 1u << 29));
    const uint32_t pcr = b.cgu(0x3Cu), pcr1 = b.cgu(0x48u);
    CHECK((pcr >> 31) && (pcr >> 25 & 1u) && (pcr >> 23 & 3u) == 3u && !(pcr >> 20 & 7u));
    CHECK((pcr & 0x000FFFFFu) == (kPcrDefault & 0x000FFFFFu)); // the tuning of the PHY
    CHECK((pcr1 >> 28 & 1u) && (pcr1 >> 24 & 0xFu) == 0xAu && (pcr1 >> 22 & 3u) == 3u && (pcr1 >> 18 & 3u) == 3u);
    CHECK((pcr1 & 0x3FFFFu) == (kPcr1Default & 0x3FFFFu));
    CHECK(b.cgu(0x24u) == (kOpcrDefault | 0xC0u) && b.cgu(0xC4u) == 0x1000u);
    CHECK(b.cgu(0x40u) == (0x96u | 1u << 25) && !b.cgu(0x44u));

    CHECK(ci20::g_devices.count() == before + 3u);
    const hal::PlatformDevice* const d = ci20::g_devices.data() + before;
    CHECK(d[0].phys == 0x13490000u && d[0].irq == 20u && d[0].kind == abi::kPlatformEhci && std::string(d[0].compat) == "ingenic,jz4780-ehci");
    CHECK(d[1].phys == 0x134A0000u && d[1].irq == 5u && d[1].kind == abi::kPlatformOhci && std::string(d[1].compat) == "ingenic,jz4780-ohci");
    CHECK(d[2].phys == 0x13500000u && d[2].irq == 21u && d[2].kind == abi::kPlatformDwc2 && std::string(d[2].compat) == "ingenic,jz4780-otg");
    CHECK(d[2].size == 0x40000u && !d[2].dma_offset);
}

} // namespace

uint32_t ci20::reg_r(uint32_t addr) { return g_board->read(addr); }
void ci20::reg_w(uint32_t addr, uint32_t v) { g_board->write(addr, v); }

int main() {
    alignas(4096) static uint8_t ram[64 * 4096];
    ci20::g_mem.set_direct(reinterpret_cast<uintptr_t>(ram) - 0x100000u);
    ci20::g_mem.add(0x100000u, sizeof(ram));
    sequence(25, 25, 1u << 30 | 24u); // MPLL 1200 MHz
    sequence(0, 24, 23u);             // SCLK_A 1152 MHz
    sequence(0, 0, 3u << 30);         // neither: the clock of the PHY without a divider
    {
        Board b(25, 25);
        b.settles = false;
        g_board = &b;
        const uint32_t before = ci20::g_devices.count();
        ci20::add_usb();
        CHECK(ci20::g_devices.count() == before && !mips_hal::g_log.empty() && !b.vbus());
    }
    std::printf("ci20 usb: %d checks, %d failed\n", g_checks, g_failed);
    return g_failed != 0;
}
