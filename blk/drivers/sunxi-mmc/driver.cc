// Allwinner SD host attachment to the block service
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/blk_drv.h"
#include "dma.h"
#include "speed.h"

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

    DmaMem dma;
    sunxi::Speed mode;
    bool use_dma = false;
    uint32_t index = 0;
    uint64_t retry_at = 0;

    bool present(abi::IoRing& ring) const {
        abi::Sqe q = usr::make_sqe(abi::OpCode::kDevMap, 0, 0, 0, abi::kDevMapMediaPresent, 100);
        q.aux[0] = index;
        return usr::ring_call(ring, q) == 1;
    }

    void error(abi::IoRing& ring) const {
        usr::KlogLine(ring).s("sunxi-mmc: CMD").u(host.last_cmd).s(" failed, interrupt=").x(host.status)
            .s(" idst=").x(host.idst).s(" status=").x(host.io.read(sunxi::kStatus));
    }

    void report(abi::IoRing& ring) const {
        const auto divisor = !mode.high_speed && host.module_hz > 25000000u ? 2u : 1u;
        usr::KlogLine(ring).s("sunxi-mmc: ").u(mode.width).s("-bit ").u(host.module_hz / divisor / 1000u)
            .s(use_dma ? " kHz IDMA" : " kHz PIO");
    }

    // A mode switch may leave the card and host out of sync. Always
    // re-identify from idle before trying a more conservative setting.
    bool configure(abi::IoRing& ring, bool high) {
        mode = {};
        host.idst = 0;
        if (!host.init() || !sunxi::dma_idle(host)) return false;
        while (use_dma && !sunxi::negotiate(host, mode, high)) {
            error(ring);
            if (!host.init() || !sunxi::dma_idle(host)) return false;
            if (!high) break; // Stay in one-bit default mode.
            high = false;
        }
        report(ring);
        return true;
    }

    bool read(uint64_t sector, uint8_t* buf, uint32_t len) {
        if (use_dma) return sunxi::dma_read(host, dma, sector, buf, len);
        for (uint32_t off = 0; off < len; off += 512)
            if (!host.read(sector + off / 512, buf + off, len - off < 512 ? len - off : 512)) return false;
        return true;
    }

    bool valid(uint64_t sector, size_t len) const {
        return host.blocks && len && len <= max_copy_bytes && sector < sectors && (len + 511) / 512 <= sectors - sector;
    }
};

bool read_block(BlkDev* dev, abi::IoRing& ring, uint64_t sector, char* buf, size_t len) {
    auto* sd = static_cast<Sd*>(dev);
    if (!buf || !sd->valid(sector, len)) return false;
    // Drop high speed first, then fall back to single-line PIO.
    // Give an already conservative PIO request one retry after a reset.
    bool retried_pio = false;
    for (;;) {
        if (sd->read(sector, reinterpret_cast<uint8_t*>(buf), static_cast<uint32_t>(len))) return true;
        sd->error(ring);
        if (retried_pio || !sd->present(ring)) break;
        retried_pio = !sd->use_dma;
        if (!sd->mode.high_speed) sd->use_dma = false;
        if (!sd->configure(ring, false)) break;
    }
    sd->host.blocks = 0;
    return false;
}

bool write_block(BlkDev* dev, abi::IoRing& ring, uint64_t sector, const char* buf, size_t len) {
    auto* sd = static_cast<Sd*>(dev);
    if (!buf || !sd->valid(sector, len)) return false;
    const auto* src = reinterpret_cast<const uint8_t*>(buf);
    // Only whole sectors can be submitted directly. Keep the read-modify-write
    // path for a final partial sector and for controllers without IDMA.
    if (sd->use_dma && !(len & 511u)) {
        if (sunxi::dma_write(sd->host, sd->dma, sector, src, static_cast<uint32_t>(len))) return true;
    } else {
        size_t off = 0;
        while (off < len) {
            const auto n = static_cast<uint32_t>(len - off < 512 ? len - off : 512);
            if (!sd->host.write(sector + off / 512, src + off, n)) break;
            off += n;
        }
        if (off == len) return true;
    }
    sd->error(ring);
    sd->host.blocks = 0; // Never replay an uncertain write.
    return false;
}

bool media_ready(BlkDev* dev, abi::IoRing& ring, bool online) {
    auto* sd = static_cast<Sd*>(dev);
    if (!sd->present(ring)) {
        sd->retry_at = 0;
        return false;
    }
    if (online) {
        // A transient command error alone need not drop a mounted card.
        for (unsigned attempt = 0; attempt < 2; ++attempt)
            if (sd->host.selected()) return true;
        return false;
    }

    const uint64_t now = usr::clock_us(ring);
    if (now < sd->retry_at) return false;
    // Debounce insertion with the controller still idle.
    usr::sleep_ms(ring, 20);
    if (!sd->present(ring)) return false;
    // The previous disk's endpoints and cached pages have already gone.
    // Only here may the host accept another CID.
    sd->host.identified = false;
    sd->host.blocks = 0;
    sd->use_dma = sd->dma.bytes != 0;
    if (!sd->configure(ring, sd->host.module_hz > 25000000u) || !sd->present(ring)) {
        sd->retry_at = now + 1000000u;
        return false;
    }
    sd->retry_at = 0;
    sd->sectors = sd->host.blocks;
    sd->max_copy_bytes = sd->use_dma ? sunxi::kMaxTransfer : 512;
    sd->write_sector = sd->host.writable ? write_block : nullptr;
    usr::KlogLine(ring).s("sunxi-mmc: SD card, ").u(static_cast<uint32_t>(sd->sectors >> 11)).s(sd->host.writable ? " MiB" : " MiB, read only");
    return true;
}

} // namespace

BlkDev* probe_sunxi_mmc(abi::IoRing& ring, const abi::PlatformDevInfo& info, uint32_t index) {
    if (!info.mmio_va || info.mmio_size < sunxi::kFifo + 4u) return nullptr;
    auto* sd = usr::make<Sd>();
    if (!sd) return nullptr;
    sd->host.io = {reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va)), &ring};
    if (info.clock_hz) sd->host.module_hz = info.clock_hz;
    sd->index = index;
    (void)sd->dma.alloc(ring, sunxi::kDmaBytes, kDma32);
    sd->name = "sunxi-mmc";
    sd->read_sector = read_block;
    sd->media_ready = media_ready;
    sd->release = [](BlkDev* dev, abi::IoRing& r) {
        auto* card = static_cast<Sd*>(dev);
        if (sunxi::dma_idle(card->host)) card->dma.free(r);
        usr::destroy(card);
    };
    return sd;
}

} // namespace blk
