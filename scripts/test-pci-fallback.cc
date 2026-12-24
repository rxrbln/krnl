// Run with c++ -std=c++20 -Iinclude -I. scripts/test-pci-fallback.cc kern/pci.cc -o /tmp/test-pci-fallback
// SPDX-License-Identifier: GPL-2.0-only
#include "kern/pci.h"
#include <cassert>

using namespace kern::pci;

namespace {
uint32_t config[2][64];
uint32_t read32(uint8_t bus, uint8_t slot, uint8_t fn, uint16_t reg) {
    assert(bus == 0);
    if (slot == 0x1d) return reg == abi::kPciRegBridgeMem ? 0xe000e000u : 0u;
    assert(slot == 0x15 && fn < 2);
    return config[fn][reg / 4];
}
void write32(uint8_t bus, uint8_t slot, uint8_t fn, uint16_t reg, uint32_t val) {
    assert(bus == 0 && slot == 0x15 && fn < 2);
    config[fn][reg / 4] = val;
}
}

int main() {
    hal::HalOps hal{};
    hal.pci_read32 = read32;
    hal.pci_write32 = write32;

    // Root I2C functions precede the bridge to a second Intel NVMe controller.
    Bar bars[5][abi::kPciNumBars]{};
    Node nodes[] = {{{0, 0x15, 0}, -1, 0, bars[0]}, {{0, 0x15, 1}, -1, 0, bars[1]},
                    {{0, 0x1d, 6}, -1, 1, bars[2]}, {{0x6f, 0, 0}, 2, 0, bars[3]},
                    {{0, 2, 0}, -1, 0, bars[4]}};
    bars[0][0] = bars[1][0] = {0, 4096, abi::kPciBarMem64};
    bars[3][0] = {0xe0010000, 16384, abi::kPciBarMem64};
    bars[3][4] = {0xe0000000, 65536, abi::kPciBarMem64};
    bars[4][0] = {0, 32u << 20, 0};
    bars[4][1] = {0, 4096, 0};
    bars[4][2] = {0xe0101000, 4096, 0};
    Range host{0xe0000000, 0xefffffff}, reserved{0xe0100000, 0xe0100fff};
    Topology t{nodes, 5, &host, 1, &reserved, 1, [](void*, const CfgChange& c) { assert(c.ok); },
               [](void*, const AssignResult&) {}, nullptr, true};
    assign_unset_bars(hal, t);
    assert(bars[0][0].addr == 0xe0102000 && bars[1][0].addr == 0xe0103000);
    assert(config[0][4] == 0xe0102000 && config[1][4] == 0xe0103000);
    assert(!bars[4][0].addr && !bars[4][1].addr);

    // No hole left. Do not use the unused part of a sibling's window or grow it for a child.
    host.limit = 0xe0103fff;
    bars[4][0] = {0, 4096, 0};
    bars[3][0] = {0, 1u << 20, 0};
    assign_unset_bars(hal, t);
    assert(!bars[4][0].addr && !bars[3][0].addr);
}
