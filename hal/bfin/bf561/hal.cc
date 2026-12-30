// ADSP-BF561, with SDRAM set up by the boot loader
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "../common/bfin_hal.h"

namespace {

constexpr BfinChip kChip{
    .sic_words = 2u,
    .sic_imask = 0xFFC0010Cu,
    .sic_isr = 0xFFC00114u,
    .sic_iwr = 0xFFC0011Cu,
    .sic_iar = 0xFFC00124u,
    .sic_iars = 4u,
    .copy_dma = 0xFFC01F00u, // MDMA1 stream 0
    .dma_count = 24u,
    .flags = 48u,
    .core_irq = 62u,
};

// 12 channels of DMA1, 12 of DMA2 with the serial devices
DmaChannel g_dma[kChip.dma_count];
uint32_t dma_channel(hal::IrqId irq) { return irq - 11u; }
uint32_t dma_regs(uint32_t channel) { return (channel < 12u ? 0xFFC01C00u : 0xFFC00C00u) + channel % 12u * 0x40u; }

// PF0 to PF15, PF16 to PF31, PF32 to PF47
uint32_t flag_regs(uint32_t flag) { return flag < 16u ? 0xFFC00700u : flag < 32u ? 0xFFC01500u : 0xFFC01700u; }
// Anomaly 05000323: outputs can change unless a register with the same address bits 4 to 6 is read next
void flags_done(uint32_t reg) { (void)bfin::read16((reg & 0x70u) ? 0xFFC00830u : 0xFFC00104u); } // SPORT0_STAT, SICA_SYSCR

} // namespace

#if BFIN_CPUS > 1
#include "smp.h"
#else
extern "C" void hal_relax() {}
#endif
