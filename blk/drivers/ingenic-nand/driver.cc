// Ingenic JZ4780 NAND flash driver: NEMC chip select 1 with the BCH engine
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/ingenic_nand.h"
#include "common/fdt_prop.h"
#include "drivers/ingenic-nand/ingenic_nand.h"
#include "nand/delay.h"
#include "nand/nand_disk.h"

namespace blk {
namespace {

// ci20.dts:436-471, the same as MTDPARTS_DEFAULT of U-Boot
constexpr uint64_t kMiB = (1u << 20) / nand::kSectorBytes;
constexpr FixedPart kParts[] = {
    {"u-boot-spl", 0, 8 * kMiB}, {"u-boot", 8 * kMiB, 2 * kMiB}, {"u-boot-env", 10 * kMiB, 2 * kMiB}, {"boot", 12 * kMiB, 64 * kMiB}, {"system", 76 * kMiB, 0},
};

class Mmio {
public:
    explicit Mmio(abi::IoRing& ring) : _ring(ring) {}

    bool map(const abi::PlatformDevInfo& info, uint32_t index) {
        abi::PlatformDevInfo nemc{}, bch{};
        if (!info.mmio_va || info.mmio_size < ingenic::kWindowBytes || usr::dt_map_reg(_ring, index, 1u, nemc) != 0 ||
            usr::dt_map_reg(_ring, index, 2u, bch) != 0 || nemc.mmio_size < ingenic::kNemcBytes || bch.mmio_size < ingenic::kBchBytes)
            return false;
        _nand = reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(info.mmio_va));
        _nemc = reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(nemc.mmio_va));
        _bch = reinterpret_cast<volatile uint8_t*>(static_cast<uintptr_t>(bch.mmio_va));
        _index = index;
        _irq.claim(_ring, info.irq);
        return _delay.calibrate(_ring, [this] { (void)nemc_r(ingenic::kNfcsr); });
    }

    uint8_t  nand_r8(uint32_t off) { return _nand[off]; }
    void     nand_w8(uint32_t off, uint8_t v) { _nand[off] = v; }
    uint32_t nemc_r(uint32_t off) { return r32(_nemc + off); }
    void     nemc_w(uint32_t off, uint32_t v) { w32(_nemc + off, v); }
    uint32_t bch_r(uint32_t off) { return r32(_bch + off); }
    void     bch_w(uint32_t off, uint32_t v) { w32(_bch + off, v); }
    void     bch_w8(uint32_t off, uint8_t v) { _bch[off] = v; }

    // Uncached accesses keep their order, and each read takes its time.
    void delay_ns(uint32_t ns) { _delay.wait_ns(ns, [this] { (void)nemc_r(ingenic::kNfcsr); }); }

    // The level of R/B#, which may be from before the command: it only tells when to look.
    template <class Done> bool wait_ready(uint32_t ms, Done done) { return wait_done(_ring, &_irq, ms, done); }

    bool protect(bool on) {
        abi::PlatformCall pc{};
        pc.op = abi::kIngenicNandProtect;
        pc.arg[0] = on;
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&pc), sizeof(pc), abi::kDevMapPlatformCall, 100);
        q.aux[0] = _index;
        return usr::ring_call(_ring, q) == abi::kErrOk;
    }

    template <class Done> bool poll(uint32_t ms, Done done) { return wait_done(_ring, nullptr, ms, done); }

private:
    static uint32_t r32(volatile uint8_t* p) { return abi::le32_to_cpu(*reinterpret_cast<volatile uint32_t*>(p)); }
    static void w32(volatile uint8_t* p, uint32_t v) { *reinterpret_cast<volatile uint32_t*>(p) = abi::cpu_to_le32(v); }

    abi::IoRing& _ring;
    IrqLine _irq;
    nand::Delay _delay;
    volatile uint8_t *_nand = nullptr, *_nemc = nullptr, *_bch = nullptr;
    uint32_t _index = 0;
};

struct Nand : nand::Disk {
    explicit Nand(abi::IoRing& ring) : io(ring), controller(io), chip(controller) {}
    Mmio io;
    ingenic::Controller<Mmio> controller;
    nand::Chip chip;
};

} // namespace

BlkDev* probe_ingenic_nand(abi::IoRing& ring, const abi::PlatformDevInfo& info, uint32_t index) {
    void* const mem = usr::malloc(sizeof(Nand));
    if (!mem) return nullptr;
    auto* n = new (mem) Nand(ring);
    const char* failed = nullptr;
    if (!n->io.map(info, index)) failed = "no registers or clock";
    if (!failed && !n->chip.identify()) failed = "no chip that is known";
    const nand::Geometry& g = n->chip.geometry();
    if (!failed && !n->chip.start(n->controller, ingenic::kBootBytes / g.block_bytes(), ingenic::layout_certain(g))) failed = "cannot read the chip";
    if (failed) {
        nand::log_failed(ring, "ingenic-nand", failed, g);
        usr::destroy(n);
        return nullptr;
    }
    n->init(n->chip, "ingenic-nand");
    n->fixed_parts = kParts;
    n->fixed_part_count = sizeof(kParts) / sizeof(kParts[0]);
    n->release = [](BlkDev* dev, abi::IoRing&) {
        auto* self = static_cast<Nand*>(dev);
        (void)self->io.protect(true);
        usr::destroy(self);
    };
    n->describe(ring);
    return n;
}

} // namespace blk
