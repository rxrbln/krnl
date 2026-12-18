// Allwinner SD host attachment to the block service
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/blk_drv.h"
#include "host.h"

namespace blk {
namespace {

struct Mmio {
    volatile uint32_t* regs;
    abi::IoRing* ring;

    uint32_t read(uint32_t reg) const { return abi::le32_to_cpu(regs[reg / 4]); }
    void write(uint32_t reg, uint32_t value) { regs[reg / 4] = abi::cpu_to_le32(value); }
    uint64_t now_us() const { return usr::clock_us(*ring); }
    void sleep_ms(uint32_t ms) { usr::sleep_ms(*ring, ms); }
};

struct Sd : BlkDev {
    sunxi::Host<Mmio> host;

    void error(abi::IoRing& ring) const {
        usr::KlogLine(ring).s("sunxi-mmc: CMD").u(host.last_cmd).s(" failed, interrupt=").x(host.status);
    }
};

bool read_block(BlkDev* dev, abi::IoRing& ring, uint64_t sector, char* buf, size_t len) {
    auto* sd = static_cast<Sd*>(dev);
    if (!buf || !len || len > 512 || sector >= sd->sectors) return false;
    if (sd->host.read(sector, reinterpret_cast<uint8_t*>(buf), static_cast<uint32_t>(len))) return true;
    sd->error(ring);
    // A timed-out transfer may still own the FIFO. Reset the controller and
    // re-identify the card before retrying. Never replay a failed write.
    if (!sd->host.blocks || !sd->host.init()) return false;
    if (sd->host.read(sector, reinterpret_cast<uint8_t*>(buf), static_cast<uint32_t>(len))) return true;
    sd->error(ring);
    sd->host.blocks = 0;
    return false;
}

bool write_block(BlkDev* dev, abi::IoRing& ring, uint64_t sector, const char* buf, size_t len) {
    auto* sd = static_cast<Sd*>(dev);
    if (!buf || !len || len > 512 || sector >= sd->sectors) return false;
    if (sd->host.write(sector, reinterpret_cast<const uint8_t*>(buf), static_cast<uint32_t>(len))) return true;
    sd->error(ring);
    sd->host.blocks = 0;
    return false;
}

} // namespace

BlkDev* probe_sunxi_mmc(abi::IoRing& ring, const abi::PlatformDevInfo& info) {
    if (!info.mmio_va || info.mmio_size < sunxi::kFifo + 4u) return nullptr;
    auto* sd = usr::make<Sd>();
    if (!sd) return nullptr;
    sd->host.io = {reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va)), &ring};
    if (!sd->host.init()) {
        sd->error(ring);
        usr::destroy(sd);
        return nullptr;
    }
    sd->name = "sunxi-mmc";
    sd->sectors = sd->host.blocks;
    sd->read_sector = read_block;
    if (sd->host.writable) sd->write_sector = write_block;
    sd->release = [](BlkDev* dev, abi::IoRing&) { usr::destroy(static_cast<Sd*>(dev)); };
    usr::KlogLine(ring).s("sunxi-mmc: SD card, ").u(static_cast<uint32_t>(sd->sectors >> 11)).s(sd->host.writable ? " MiB" : " MiB, read only");
    return sd;
}

} // namespace blk
