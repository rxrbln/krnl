// Host test for AHCI port startup with a memory-backed BAR.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// c++ -std=c++20 -O2 -ffunction-sections -Wl,--gc-sections -Iinclude -Iuser -Iblk scripts/test-ahci-probe.cc -o build/test-ahci-probe

#include "fake-kernel.h"
#include "drivers/ahci/driver.cc"

// Controller-specific startup checks can take the device instead of the port.
template<class D>
bool start(D& d, abi::IoRing& ring) {
    if constexpr (requires { blk::ahci_start_port(d, ring); }) return blk::ahci_start_port(d, ring);
    else return blk::ahci_start_port(d.port, ring);
}

int main() {
    static abi::IoRing ring{};
    usr::ring_init(ring);
    uint32_t regs[32]{};
    blk::AhciDev dev{};
    dev.port = reinterpret_cast<uintptr_t>(regs);
    const auto cmd = dev.port + 0x18, tfd = dev.port + 0x20, ctl = dev.port + 0x2C;
    constexpr uint32_t st = 1, fre = 1u << 4, fr = 1u << 14, cr = 1u << 15;
    constexpr uint32_t alpm = (1u << 26) | (1u << 27);
    bool early = false, deliver = true;
    fake::device = [&] {
        uint32_t c = blk::a_r32(cmd);
        if ((c & st) && (blk::a_r32(tfd) & 0x88u)) early = true;
        if (c & fre) {
            c |= fr;
            if (deliver) blk::a_w32(tfd, 0x50);
        }
        if (c & st) c |= cr;
        blk::a_w32(cmd, c);
    };
    blk::a_w32(cmd, alpm | 2);
    blk::a_w32(ctl, 0x20);
    blk::a_w32(tfd, 0x80);
    CHECK(start(dev, ring));
    CHECK(!early && blk::a_r32(cmd) == (2 | fre | fr | st | cr));
    CHECK(blk::a_r32(ctl) == 0x320);

    blk::a_w32(cmd, cr);
    CHECK(!start(dev, ring));
    CHECK(blk::a_r32(cmd) == cr);

    deliver = false;
    blk::a_w32(cmd, 0);
    blk::a_w32(ctl, 0x10);
    blk::a_w32(tfd, 8);
    blk::a_w32(dev.port + 0x28, 0x123);
    CHECK(!start(dev, ring));
    CHECK(!early && blk::a_r32(cmd) == (fre | fr));
    CHECK(blk::a_r32(ctl) == 0x10);
    CHECK(fake::log.find("SSTS 00000123 DET 3 IPM 1") != std::string::npos);
    CHECK(fake::log.find("TFD 00000008") != std::string::npos);
    return fake::result("ahci-probe");
}
