// ADSP-BF537 and, without its Ethernet MAC, the ADSP-BF534, with SDRAM set up by the boot loader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/bfin_hal.h"

namespace {

constexpr BfinChip kChip{
    .sic_words = 1u,
    .sic_imask = 0xFFC0010Cu,
    .sic_isr = 0xFFC00120u,
    .sic_iwr = 0xFFC00124u,
    .sic_iar = 0xFFC00110u,
    .sic_iars = 4u,
    .copy_dma = 0xFFC00F00u, // MDMA stream 0
    .dma_count = 12u,
    .flags = 48u,
    .port_functions = 0xFFC03200u,
};

DmaChannel g_dma[kChip.dma_count];
uint32_t dma_channel(hal::IrqId irq) {
    // PPI, Ethernet receive and transmit, SPORT0, SPORT1, SPI, UART0, UART1
    constexpr uint8_t kIrqs[kChip.dma_count] = {4, 17, 18, 5, 6, 7, 8, 10, 11, 12, 13, 14};
    uint32_t n = 0;
    while (n < kChip.dma_count && kIrqs[n] != irq) ++n;
    return n;
}
uint32_t dma_regs(uint32_t channel) { return 0xFFC00C00u + channel * 0x40u; }

// Ports F, G and H
uint32_t flag_regs(uint32_t flag) { return flag < 16u ? 0xFFC00700u : flag < 32u ? 0xFFC01500u : 0xFFC01700u; }
void flags_done(uint32_t) {}

} // namespace

extern "C" void hal_relax() {}
