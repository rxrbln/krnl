// Broadcom BCM2835/BCM2711 SPI0 master driver implementation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "bcm_spi.h"
#include "common/hwio.h"
#include "common/klog.h"

namespace spi {

uint32_t BcmSpi::rd(uint32_t off) const {
    return usr::mmio_le_r32(base + off);
}

void BcmSpi::wr(uint32_t off, uint32_t v) const {
    usr::mmio_le_w32(base + off, v);
}

uint32_t BcmSpi::base_cs(uint8_t chip_select) const {
    const uint8_t sel = (chip_select <= 2u) ? chip_select : cs;
    uint32_t v = static_cast<uint32_t>(sel & 3u);
    if (mode & 1u) v |= kCsCpha;
    if (mode & 2u) v |= kCsCpol;
    return v;
}

void BcmSpi::init(uintptr_t mmio_va, uint32_t clk_hz) {
    base = mmio_va;
    core_clk_hz = clk_hz ? clk_hz : kDefaultCoreClkHz;
    wr(kRegCs, kCsClearTx | kCsClearRx);
    configure(1000000u, 0u, 0u);
}

void BcmSpi::configure(uint32_t target_hz, uint8_t spi_mode, uint8_t chip_select) {
    if (!base) return;
    mode = spi_mode & 3u;
    cs = (chip_select <= 2u) ? chip_select : 0u;
    speed_hz = target_hz ? target_hz : 1000000u;

    uint32_t cdiv = (core_clk_hz + speed_hz - 1u) / speed_hz;
    // BCM2835/2711 SPI0 rounds CDIV to a power-of-two / even divider (0 == 65536).
    cdiv = (cdiv + 1u) & ~1u;
    if (cdiv < 2u) cdiv = 2u;
    if (cdiv >= 65536u) cdiv = 0u;

    wr(kRegClk, cdiv);
    wr(kRegCs, base_cs(cs) | kCsClearTx | kCsClearRx);
}

bool BcmSpi::transfer(const uint8_t* tx, uint8_t* rx, size_t len, uint8_t chip_select) {
    if (!base) return false;
    if (len == 0u) return true;

    const uint32_t ctl = base_cs(chip_select);
    wr(kRegCs, ctl | kCsClearTx | kCsClearRx);
    wr(kRegCs, ctl | kCsTa);

    size_t tx_pos = 0;
    size_t rx_pos = 0;
    uint32_t stall = 0;
    constexpr uint32_t kMaxStall = 2000000u;

    while (rx_pos < len) {
        bool progress = false;
        while (tx_pos < len && (rd(kRegCs) & kCsTxd)) {
            const uint8_t out_b = tx ? tx[tx_pos] : 0u;
            wr(kRegFifo, out_b);
            ++tx_pos;
            progress = true;
        }
        while (rx_pos < tx_pos && (rd(kRegCs) & kCsRxd)) {
            const uint8_t in_b = static_cast<uint8_t>(rd(kRegFifo) & 0xFFu);
            if (rx) rx[rx_pos] = in_b;
            ++rx_pos;
            progress = true;
        }
        if (progress) {
            stall = 0;
        } else if (++stall >= kMaxStall) {
            wr(kRegCs, ctl | kCsClearTx | kCsClearRx);
            return false;
        }
    }

    bool done = false;
    for (uint32_t i = 0; i < kMaxStall; ++i) {
        if (rd(kRegCs) & kCsDone) {
            done = true;
            break;
        }
    }
    wr(kRegCs, ctl);
    return done;
}

bool BcmSpi::dma_prepare(uint32_t len, uint8_t chip_select) {
    if (!base || len == 0u || len > 0xFFFFu) return false;
    const uint32_t ctl = base_cs(chip_select);
    wr(kRegCs, ctl | kCsClearTx | kCsClearRx);
    wr(kRegDlen, len);
    // Standard BCM2835/2711 DMA DREQ/panic thresholds: RPANIC=32, RDREQ=16, TPANIC=16, TDREQ=32.
    wr(kRegDc, (32u << 24) | (16u << 16) | (16u << 8) | 32u);
    usr::io_mb();
    wr(kRegCs, ctl | kCsTa | kCsDmaEn | kCsAdcs);
    return true;
}

void BcmSpi::dma_finish() {
    if (!base) return;
    wr(kRegCs, base_cs(cs) | kCsClearTx | kCsClearRx);
    wr(kRegDlen, 0u);
}

bool probe_bcm_spi(abi::IoRing& ring, const abi::PlatformDevInfo& dev, BcmSpi& out) {
    if (dev.kind != abi::kPlatformBcmSpi || !dev.mmio_va || dev.mmio_size < 0x18u) return false;
    out.init(static_cast<uintptr_t>(dev.mmio_va), dev.clock_hz);
    usr::KlogLine(ring).s("bcm-spi: SPI0 ready clk=").u(out.core_clk_hz / 1000000u).s("MHz");
    return true;
}

} // namespace spi
