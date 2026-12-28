// SB800/FCH PM registers an SMBus driver may use through kDevMapSmbusPm and its IMC use (include/hw/amd_fch_pm.h),
// against the choices of Linux 7.3 drivers/i2c/busses/i2c-piix4.c (388-398 layout, 443-470 port select, 1037-1053 IMC)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include <cstdio>
#include <vector>
#include "hw/amd_fch_pm.h"

namespace {

int g_checks = 0, g_failed = 0;

struct Want {
    const char* what;
    uint16_t    vendor, device;
    uint8_t     rev, reg2f;
    bool        sb800, new_layout;
    uint8_t     sel_reg, sel_mask;
    uint32_t    ports;
};

struct Reg {
    uint8_t reg;
    bool    read;
    uint8_t write;
};

void expect(const Want& w, const std::vector<Reg>& regs) {
    const hw::fch::SmbusPm p = hw::fch::smbus_pm(w.vendor, w.device, w.rev, w.reg2f);
    ++g_checks;
    if (hw::fch::amd_aux(p, w.vendor) != (w.vendor == 0x1022 && w.new_layout) || p.sb800 != w.sb800 || (w.sb800 && (p.new_layout != w.new_layout || p.sel_reg != w.sel_reg || p.sel_mask != w.sel_mask ||
                                           p.ports != w.ports || (p.sel_mask >> p.sel_shift) != 3u))) {
        ++g_failed;
        std::printf("FAIL %s: sb800 %d layout %d select 0x%02x/0x%02x, %u ports\n", w.what, p.sb800, p.new_layout, p.sel_reg, p.sel_mask, p.ports);
    }
    for (const Reg& r : regs) {
        uint8_t mask = 0xff;
        const bool read = hw::fch::smbus_pm_access(p, r.reg, &mask);
        ++g_checks;
        if (read != r.read || (read && mask != r.write)) {
            ++g_failed;
            std::printf("FAIL %s: PM 0x%02x read %d write 0x%02x, wanted %d 0x%02x\n", w.what, r.reg, read, read ? mask : 0, r.read, r.write);
        }
    }
}

// Registers nobody but kCapSuper may touch on any chip: ACPI, watchdog, decode and clock control
const std::vector<Reg> kOthers = {{0x03, false, 0}, {0x04, false, 0}, {0x10, false, 0}, {0x24, false, 0}, {0x48, false, 0}, {0x60, false, 0},
                                  {0xc0, false, 0}, {0xff, false, 0}};

std::vector<Reg> with(std::vector<Reg> regs, bool others = true) {
    if (others) regs.insert(regs.end(), kOthers.begin(), kOthers.end());
    return regs;
}

} // namespace

int main() {
    expect({"Intel PIIX4", 0x8086, 0x7113, 0, 0, false, false, 0, 0, 0}, with({{0x2c, false, 0}, {0x00, false, 0}}));
    expect({"ATI SB700", 0x1002, 0x4385, 0x3c, 0, false, false, 0, 0, 0}, with({{0x2c, false, 0}, {0x2f, false, 0}}));
    expect({"ATI SB800, select in 0x2c", 0x1002, 0x4385, 0x42, 0, true, false, 0x2c, 0x06, 4},
           with({{0x2c, true, 0x06}, {0x2d, true, 0}, {0x28, true, 0}, {0x29, true, 0}, {0x2f, true, 0}, {0x2e, false, 0}, {0x00, false, 0}, {0x02, false, 0}}));
    expect({"ATI SB800, select in 0x2e", 0x1002, 0x4385, 0x42, 1, true, false, 0x2e, 0x06, 4},
           with({{0x2c, true, 0}, {0x2d, true, 0}, {0x2e, true, 0x06}, {0x2f, true, 0}, {0x28, true, 0}}));
    expect({"Hudson-2 rev 0x14", 0x1022, 0x780b, 0x14, 0, true, false, 0x2e, 0x06, 4},
           with({{0x2c, true, 0}, {0x2d, true, 0}, {0x2e, true, 0x06}, {0x28, false, 0}, {0x2f, false, 0}, {0x02, false, 0}}));
    expect({"Hudson-2 rev 0x3a", 0x1022, 0x780b, 0x3a, 0, true, false, 0x02, 0x18, 2},
           with({{0x2c, true, 0}, {0x2d, true, 0}, {0x02, true, 0x18}, {0x2e, false, 0}, {0x00, false, 0}}));
    expect({"Bolton rev 0x42", 0x1022, 0x780b, 0x42, 0, true, true, 0x02, 0x18, 2},
           with({{0x00, true, 0}, {0x01, true, 0}, {0x02, true, 0x18}, {0x2c, false, 0}, {0x2e, false, 0}, {0x28, false, 0}}));
    expect({"KERNCZ rev 0x42", 0x1022, 0x790b, 0x42, 0, true, false, 0x02, 0x18, 2},
           with({{0x2c, true, 0}, {0x2d, true, 0}, {0x02, true, 0x18}, {0x00, false, 0}}));
    expect({"KERNCZ rev 0x51", 0x1022, 0x790b, 0x51, 0, true, true, 0x02, 0x18, 2},
           with({{0x00, true, 0}, {0x01, true, 0}, {0x02, true, 0x18}, {0x2c, false, 0}, {0x2f, false, 0}}));
    expect({"Hygon", 0x1d94, 0x790b, 0x00, 0, true, true, 0x02, 0x18, 2}, with({{0x00, true, 0}, {0x01, true, 0}, {0x02, true, 0x18}, {0x2c, false, 0}}));
    // IMC: only KERNCZ with bit 7 of 00:14.3 config 0x40; block transfers with the mailbox granted, none without it
    const struct {
        const char* what;
        uint16_t    vendor, device;
        uint8_t     rev;
        uint32_t    cfg40;
        bool        active;
    } imcs[] = {{"KERNCZ, IMC on", 0x1022, 0x790b, 0x51, 0x80, true}, {"KERNCZ, IMC off", 0x1022, 0x790b, 0x51, 0x7f, false},
                {"Hygon, IMC on", 0x1d94, 0x790b, 0x00, 0x80, true},  {"Bolton, bit 7 set", 0x1022, 0x780b, 0x42, 0x80, false},
                {"ATI SB800, bit 7 set", 0x1002, 0x4385, 0x42, 0x80, false}, {"PIIX4, bit 7 set", 0x8086, 0x7113, 0, 0x80, false}};
    for (const auto& c : imcs) {
        ++g_checks;
        if (hw::fch::imc_active(hw::fch::smbus_pm(c.vendor, c.device, c.rev, 0), c.device, c.cfg40) != c.active) {
            ++g_failed;
            std::printf("FAIL %s: IMC active %d\n", c.what, !c.active);
        }
    }
    using hw::fch::ImcUse;
    const struct {
        bool   active, mailbox;
        ImcUse use;
    } uses[] = {{false, false, ImcUse::kNone}, {false, true, ImcUse::kNone}, {true, true, ImcUse::kNotify}, {true, false, ImcUse::kNoBlock}};
    for (const auto& u : uses) {
        ++g_checks;
        if (hw::fch::imc_use(u.active, u.mailbox) != u.use) {
            ++g_failed;
            std::printf("FAIL IMC active %d mailbox %d: use %d\n", u.active, u.mailbox, static_cast<int>(hw::fch::imc_use(u.active, u.mailbox)));
        }
    }
    std::printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed != 0;
}
