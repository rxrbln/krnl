// What is around the chip, from the device tree in the kernel image (hal/bfin/boards)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/platform.h"
#include "hal/fdt.h"

namespace {

constexpr uint32_t kMaxDevices = 32u; // bits of AspaceRec::devices
constexpr uint32_t kMaxFlags = 48u;

// Its driver reaches the registers through a page of its own (KRNL_BFIN_DEVICES).
struct Device {
    uint32_t kind; // abi::PlatformDeviceKind
    uint32_t base, size;
    uint32_t irq;  // or that of its receive DMA channel, the transmit channel has the next one
    uint32_t node; // hal::PlatformDevice::fdt_node
};

// A chip on the SPI bus. The kernel selects it, by any flag pin.
struct SpiChip {
    const char *name, *node;
    uint32_t max_hz, mode; // abi::SpiChip
    uint32_t flag;
    bool active_low;
};

struct Board {
    const char* name;
    const char* cmdline;
    uint32_t clkin_hz, ram_bytes;
    uint32_t console_baud;
    bool rtc;
    Device devices[kMaxDevices]; // the console's UART first
    uint32_t device_count;
    SpiChip spi_chips[kMaxFlags];
    uint32_t spi_chip_count;
} g_board;

// Flag pins

constexpr uint32_t kFlagClear = 0x04u, kFlagSet = 0x08u, kFlagDirection = 0x30u;

void flag_write(uint32_t flag, bool high) {
    const uint32_t reg = flag_regs(flag) + (high ? kFlagSet : kFlagClear);
    bfin::write16(reg, static_cast<uint16_t>(1u << flag % 16u));
    flags_done(reg);
}
void flag_direction(uint32_t flag, bool output) {
    const uint32_t reg = flag_regs(flag) + kFlagDirection, bit = 1u << flag % 16u;
    bfin::write16(reg, static_cast<uint16_t>(output ? bfin::read16(reg) | bit : bfin::read16(reg) & ~bit));
    flags_done(reg);
}
void flag_output(uint32_t flag, bool high) {
    flag_write(flag, high);
    flag_direction(flag, true);
}

constexpr struct { const char* compatible; uint32_t kind; } kDrivers[] = {
    {"adi,bfin-uart", abi::kPlatformBfinUart},
    {"adi,bfin-spi", abi::kPlatformBfinSpi},
    {"adi,bfin-sport", abi::kPlatformBfinSport},
    {"adi,bfin-twi", abi::kPlatformBfinTwi},
    {"krnl,bus-nand", abi::kPlatformBusNand},
};

using hal::fdt::Node;
using hal::fdt::detail::str_eq;

// Entry i of a list of 32-bit numbers
bool cell(const uint8_t* data, uint32_t len, uint32_t i, uint32_t& out) {
    if (!data || (i + 1u) * 4u > len) return false;
    out = abi::rd_be32(data + i * 4u);
    return true;
}

void add_device(const Node& n, uint32_t kind, bool console) {
    uint64_t base = 0, size = 0;
    uint32_t len = 0;
    if ((!console && g_board.device_count == kMaxDevices) || !n.get_reg_phys(0, base, size) || base % kPageSize + size > kPageSize) return;
    Device& d = g_board.devices[console ? 0u : g_board.device_count++];
    d = {kind, static_cast<uint32_t>(base), static_cast<uint32_t>(size), 0u, n.offset + 1u};
    (void)n.first_irq(d.irq);
    if (console) g_board.console_baud = n.prop_u32("current-speed", 57600u);
    const uint8_t* const pins = n.prop("adi,pins", &len);
    uint32_t port = 0, mask = 0, mux = 0;
    if (!kChip.port_functions || !cell(pins, len, 0u, port) || !cell(pins, len, 1u, mask) || !cell(pins, len, 2u, mux)) return;
    bfin::set16(kChip.port_functions + port * 4u, static_cast<uint16_t>(mask));
    bfin::set16(kChip.port_functions + 12u, static_cast<uint16_t>(mux));
}

// reg is the chip's place in cs-gpios of the bus, whose entries have a phandle, the flag and 1 for active low
void add_spi_chip(const Node& bus, const Node& n) {
    uint64_t at = 0, none = 0;
    uint32_t len = 0;
    SpiChip c{};
    const uint8_t* const selects = bus.prop("cs-gpios", &len);
    const char* const name = n.has_compatible("jedec,spi-nor") ? abi::kSpiFlash : n.first_compatible();
    if (!name || g_board.spi_chip_count == kMaxFlags || !n.get_reg(0, at, none)) return;
    uint32_t low = 0;
    if (!cell(selects, len, static_cast<uint32_t>(at) * 3u + 1u, c.flag) || c.flag >= kChip.flags || !cell(selects, len, static_cast<uint32_t>(at) * 3u + 2u, low)) return;
    c.active_low = low & 1u;
    c.name = name, c.node = n.name;
    for (const char* p = name; *p; ++p) if (*p == ',') c.name = p + 1;
    c.max_hz = n.prop_u32("spi-max-frequency");
    c.mode = (n.prop("spi-cpha") ? uint32_t{abi::kSpiCpha} : 0u) | (n.prop("spi-cpol") ? uint32_t{abi::kSpiCpol} : 0u);
    flag_output(c.flag, c.active_low);
    g_board.spi_chips[g_board.spi_chip_count++] = c;
}

// Pins with one level or direction for good
void set_pins(const Node& n) {
    uint32_t len = 0, flag = 0;
    const uint8_t* const pins = n.prop("gpios", &len);
    for (uint32_t i = 0; cell(pins, len, i, flag); i += 2u) {
        if (flag >= kChip.flags) continue;
        if (n.prop("input")) flag_direction(flag, false);
        else flag_output(flag, n.prop("output-high") != nullptr);
    }
}

void read_board(uintptr_t tree) {
    hal::fdt::FdtView fdt;
    if (!hal::fdt::FdtView::parse(tree, fdt)) return;
    g_board.device_count = 1u;
    const char* console = nullptr;
    size_t console_len = 0;
    (void)fdt.stdout_path(console, console_len);
    fdt.walk([&](const Node& n) {
        uint64_t base = 0, size = 0;
        Node bus;
        if (n.depth == 0) g_board.name = n.prop_str("model");
        else if (str_eq(n.name, "chosen")) g_board.cmdline = n.prop_str("bootargs");
        else if (str_eq(n.name, "clkin")) g_board.clkin_hz = n.prop_u32("clock-frequency");
        else if (n.device_type && str_eq(n.device_type, "memory") && n.get_reg_phys(0, base, size)) g_board.ram_bytes = static_cast<uint32_t>(size);
        else if (!n.is_okay()) return;
        else if (n.prop("gpio-hog")) set_pins(n);
        else if (n.has_compatible("adi,bfin-rtc")) g_board.rtc = true;
        else if (n.ancestor(n.depth - 1u, bus) && bus.is_okay() && bus.has_compatible("adi,bfin-spi")) add_spi_chip(bus, n);
        for (const auto& d : kDrivers) if (n.has_compatible(d.compatible)) add_device(n, d.kind, console && n.path_is(console, console_len));
    });
}

} // namespace
