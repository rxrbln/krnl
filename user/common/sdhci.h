// Shared SD Host Controller (SDHCI v2/v3) register offsets, bitmasks, and command helpers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stdint.h>

#include "common/hwio.h"
#include "common/ring_client.h"

namespace usr {

// Standard SDHCI register offsets (32-bit aligned accesses for widest hardware compatibility,
// including BCM2835/2711 Arasan SDHCI which requires 32-bit MMIO reads/writes).
namespace sdhci {

constexpr uint32_t kRegSdmaAddr    = 0x00u;
constexpr uint32_t kRegBlkSizeCnt  = 0x04u; // [15:0]=BLKSIZE (with [14:12]=SDMA boundary), [31:16]=BLKCNT
constexpr uint32_t kRegArg1        = 0x08u;
constexpr uint32_t kRegXferCmd     = 0x0Cu; // [15:0]=XFER_MODE, [31:16]=CMD
constexpr uint32_t kRegResp0       = 0x10u;
constexpr uint32_t kRegResp1       = 0x14u;
constexpr uint32_t kRegResp2       = 0x18u;
constexpr uint32_t kRegResp3       = 0x1Cu;
constexpr uint32_t kRegDataPort    = 0x20u;
constexpr uint32_t kRegPresent     = 0x24u;
constexpr uint32_t kRegHostPwr     = 0x28u; // [7:0]=HOST_CTRL1, [15:8]=PWR_CTRL
constexpr uint32_t kRegClkToutRst  = 0x2Cu; // [15:0]=CLK_CTRL, [23:16]=TIMEOUT, [31:24]=SW_RESET
constexpr uint32_t kRegIntStatus   = 0x30u;
constexpr uint32_t kRegIntStatEn   = 0x34u;
constexpr uint32_t kRegIntSigEn    = 0x38u;
constexpr uint32_t kRegCaps0       = 0x40u; // bit 22 = SDMA support

// PRESENT_STATE bits
constexpr uint32_t kPresCmdInhibit = 1u << 0;
constexpr uint32_t kPresDatInhibit = 1u << 1;
constexpr uint32_t kPresInserted   = 1u << 16;
constexpr uint32_t kPresStable     = 1u << 17;

// INT_STATUS bits
constexpr uint32_t kIntCmdDone     = 1u << 0;
constexpr uint32_t kIntXferDone    = 1u << 1;
constexpr uint32_t kIntDma         = 1u << 3;
constexpr uint32_t kIntBufWrReady  = 1u << 4;
constexpr uint32_t kIntBufRdReady  = 1u << 5;
constexpr uint32_t kIntRemoved     = 1u << 7;
constexpr uint32_t kIntCard        = 1u << 8; // follows the line of the card
constexpr uint32_t kIntErrMask     = 0xFFFF8000u;

// HOST_CTRL1 and PWR_CTRL
constexpr uint32_t kHostWide4      = 1u << 1;
constexpr uint32_t kPower33        = 0xFu << 8; // 3.3 V and on

// CLK_CTRL and TIMEOUT
constexpr uint32_t kClkInternal    = 1u << 0;
constexpr uint32_t kClkStable      = 1u << 1;
constexpr uint32_t kClkCard        = 1u << 2;
constexpr uint32_t kClkDivMax      = 0x3FFu;    // version 3: base clock / 2N, N in bits 15:8 and 7:6
constexpr uint32_t kTimeoutMax     = 0xEu << 16;

// SW_RESET bits of kRegClkToutRst
constexpr uint32_t kResetAll       = 1u << 24;
constexpr uint32_t kResetCmdLine   = 1u << 25;
constexpr uint32_t kResetDatLine   = 1u << 26;

// XFER_MODE bits (low 16 bits of kRegXferCmd)
constexpr uint32_t kXferDmaEn      = 1u << 0;
constexpr uint32_t kXferBlkCntEn   = 1u << 1;
constexpr uint32_t kXferAutoCmd12  = 1u << 2;
constexpr uint32_t kXferRead       = 1u << 4;
constexpr uint32_t kXferMultiBlk   = 1u << 5;

// CMD bits (high 16 bits of kRegXferCmd)
constexpr uint32_t kCmdRespNone    = 0u << 16;
constexpr uint32_t kCmdResp136     = 1u << 16;
constexpr uint32_t kCmdResp48      = 2u << 16;
constexpr uint32_t kCmdResp48Busy  = 3u << 16;
constexpr uint32_t kCmdCrcCheck    = 1u << 19;
constexpr uint32_t kCmdIdxCheck    = 1u << 20;
constexpr uint32_t kCmdDataPresent = 1u << 21;

} // namespace sdhci

struct SdhciRegs {
    volatile uint32_t* regs = nullptr;
    // The Arasan controller of the BCM2835 may lose a write within two card clocks of the last one (Linux sdhci-iproc.c:91)
    abi::IoRing* gap_ring = nullptr;
    uint32_t gap_us = 0;
    uint32_t preserve_status = 0; // events owned by the slot, not by a command

    uint32_t r32(uint32_t off) const { return mmio_le_r32(reinterpret_cast<uintptr_t>(regs) + off); }
    void w32(uint32_t off, uint32_t v) {
        mmio_le_w32(reinterpret_cast<uintptr_t>(regs) + off, v);
        if (!gap_us) return;
        for (const uint64_t end = clock_us(*gap_ring) + gap_us; clock_us(*gap_ring) < end;) {}
    }

    bool wait_clear(uint32_t off, uint32_t mask, uint32_t loops = 200000u) const {
        for (uint32_t i = 0; i < loops; ++i) {
            if ((r32(off) & mask) == 0u) return true;
        }
        return false;
    }

    bool wait_set(uint32_t off, uint32_t mask, uint32_t loops = 200000u) const {
        for (uint32_t i = 0; i < loops; ++i) {
            const uint32_t v = r32(off);
            if (v & sdhci::kIntErrMask) return false;
            if ((v & mask) == mask) return true;
        }
        return false;
    }

    bool cmd(uint32_t idx, uint32_t arg, uint32_t flags, uint32_t* r0 = nullptr, uint32_t* r1 = nullptr,
             uint32_t* r2 = nullptr, uint32_t* r3 = nullptr) {
        const uint32_t inhibit = sdhci::kPresCmdInhibit | ((flags & sdhci::kCmdDataPresent) ? sdhci::kPresDatInhibit : 0u);
        if (!wait_clear(sdhci::kRegPresent, inhibit)) return false;

        w32(sdhci::kRegIntStatus, ~preserve_status);
        w32(sdhci::kRegArg1, arg);
        w32(sdhci::kRegXferCmd, ((idx & 0x3Fu) << 24) | flags);

        if (!wait_set(sdhci::kRegIntStatus, sdhci::kIntCmdDone)) {
            w32(sdhci::kRegIntStatus, ~preserve_status);
            return false;
        }
        w32(sdhci::kRegIntStatus, sdhci::kIntCmdDone);
        if (r0) *r0 = r32(sdhci::kRegResp0);
        if (r1) *r1 = r32(sdhci::kRegResp1);
        if (r2) *r2 = r32(sdhci::kRegResp2);
        if (r3) *r3 = r32(sdhci::kRegResp3);
        return true;
    }
};

} // namespace usr
