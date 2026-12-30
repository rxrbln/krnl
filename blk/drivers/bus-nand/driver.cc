// Raw NAND flash on a memory bus: one address for the data, one each for the command and the address latch
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/fdt_prop.h"
#include "common/hwio.h"
#include "drivers/flash_parts.h"
#include "nand/delay.h"
#include "nand/nand_disk.h"

namespace blk {
namespace {

// Chip select and the strobes come from the bus, "ready" from the status of the chip. Nothing drives WP#.
class Bus final : public nand::Controller {
public:
    explicit Bus(abi::IoRing& ring) : _ring(ring) {}

    bool map(const abi::PlatformDevInfo& info, uint32_t index) {
        uint32_t command = 0, address = 0;
        (void)usr::dt_prop_u32(_ring, index, "reg-io-width", _width);
#ifdef __bfin__
        if (_width == 1u) return false; // its programs reach registers of 16 and 32 bits
#endif
        if (!info.mmio_va || (_width != 1u && _width != 2u) || !usr::dt_prop_u32(_ring, index, "command-offset", command) ||
            !usr::dt_prop_u32(_ring, index, "address-offset", address))
            return false;
        const auto within = [&](uint32_t at) { return at && at % _width == 0u && at < info.mmio_size && info.mmio_size - at >= _width; };
        if (!within(command) || !within(address) || command == address) return false;
        _data = static_cast<uintptr_t>(info.mmio_va);
        _command = _data + command, _address = _data + address;
        return _delay.calibrate(_ring, cpu_relax);
    }

    void command(uint8_t c) override { put(_command, c); }
    void address(uint8_t a) override { put(_address, a); }
    void read(uint8_t* out, uint32_t bytes) override { for (uint32_t i = 0; i < bytes; ++i) out[i] = get(); }
    void write(const uint8_t* in, uint32_t bytes) override { for (uint32_t i = 0; i < bytes; ++i) put(_data, in[i]); }
    void delay_ns(uint32_t ns) override {
        usr::io_mb();
        _delay.wait_ns(ns, cpu_relax);
    }
    bool wait_ready(uint32_t ms) override { return wait_done(_ring, nullptr, ms, [&] { return (get() & nand::kStatusReady) != 0; }); }
    bool protect(bool) override { return true; }
    bool has_protect() const override { return false; }

private:
    uint8_t get() const { return _width == 1u ? usr::mmio_r8(_data) : static_cast<uint8_t>(usr::mmio_r16(_data)); }
    void put(uintptr_t at, uint8_t v) const {
        if (_width == 1u) usr::mmio_w8(at, v);
        else usr::mmio_w16(at, v);
    }

    abi::IoRing& _ring;
    nand::Delay _delay;
    uintptr_t _data = 0, _command = 0, _address = 0;
    uint32_t _width = 1; // bytes of an access; the chip has the lower eight bits
};

struct Nand : nand::Disk {
    explicit Nand(abi::IoRing& ring) : bus(ring), chip(bus) {}
    Bus bus;
    nand::Chip chip;
    usr::Vec<FixedPart> parts;
};

} // namespace

BlkDev* probe_bus_nand(abi::IoRing& ring, const abi::PlatformDevInfo& info, uint32_t index) {
    void* const mem = usr::malloc(sizeof(Nand));
    if (!mem) return nullptr;
    auto* const n = new (mem) Nand(ring);
    nand::Ecc* ecc = nullptr;
    const char* failed = nullptr;
    if (!n->bus.map(info, index)) failed = "no registers or clock";
    else if (!n->chip.identify()) failed = "no chip that is known";
    else if (!(ecc = nand::soft_ecc(n->chip.geometry()))) failed = "the ECC in software is too weak for the chip";
    else if (!n->chip.start(*ecc, 0, true)) failed = "cannot read the chip";
    if (failed) {
        nand::log_failed(ring, "bus-nand", failed, n->chip.geometry());
        usr::destroy(n);
        return nullptr;
    }
    n->init(n->chip, "bus-nand");
    usr::Vec<char> node;
    if (usr::dt_node_path(ring, index, node)) read_flash_parts(ring, node.data(), n->chip.geometry().bytes(), n->parts);
    n->fixed_parts = n->parts.data();
    n->fixed_part_count = static_cast<uint32_t>(n->parts.size());
    n->release = [](BlkDev* dev, abi::IoRing&) { usr::destroy(static_cast<Nand*>(dev)); };
    n->describe(ring);
    return n;
}

} // namespace blk
