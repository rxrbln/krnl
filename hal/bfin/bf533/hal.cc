// ADSP-BF533, with SDRAM set up by the boot loader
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
    .sic_iars = 3u,
    .copy_dma = 0xFFC00E00u, // MDMA stream 0
    .dma_count = 8u,
    .flags = 16u,
};

// PPI, SPORT0, SPORT1, SPI, UART
DmaChannel g_dma[kChip.dma_count];
uint32_t dma_channel(hal::IrqId irq) { return irq - 8u; }
uint32_t dma_regs(uint32_t channel) { return 0xFFC00C00u + channel * 0x40u; }

uint32_t flag_regs(uint32_t) { return 0xFFC00700u; }
// Anomaly 05000311: outputs can change unless a register with the same address bits 4 to 6 is read next
void flags_done(uint32_t reg) { (void)bfin::read16((reg & 0x70u) ? 0xFFC00830u : 0xFFC00104u); } // SPORT0_STAT, SYSCR

} // namespace

extern "C" void hal_relax() {}
