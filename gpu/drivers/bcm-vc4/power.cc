// VideoCore IV V3D power, bring-up and memory placement
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/device.h"
#include "hal/bcm_mbox.h"

namespace fb::vc4 {

namespace mbox = hal::bcm;

namespace {

// Domain switching came later than the power states, numbered from 1 instead of 0 (Linux drivers/pmdomain/bcm/
// raspberrypi-power.c rpi_has_new_domain_support, rpi_init_power_domain)
bool domain(Device& d, bool on) {
    uint32_t probe[2] = {mbox::kDomainArm, ~0u};
    const bool domains = d.firmware(d.firmware_ctx, mbox::kTagGetDomainState, probe, 2) && probe[1] != ~0u;
    uint32_t v[2] = {domains ? mbox::kDomainV3d : mbox::kPowerV3d, on ? 1u : 0u};
    return d.firmware(d.firmware_ctx, domains ? mbox::kTagSetDomainState : mbox::kTagSetPowerState, v, 2);
}

// Runs at the highest rate while on, as Linux drivers/clk/bcm/clk-raspberrypi.c has it by default
bool clock(Device& d, bool on) {
    uint32_t state[2] = {mbox::kClockV3d, on ? 1u : 0u};
    if (!d.firmware(d.firmware_ctx, mbox::kTagSetClockState, state, 2)) return false;
    if (!on) return true;
    uint32_t rate[2] = {mbox::kClockV3d, 0};
    if (!d.firmware(d.firmware_ctx, mbox::kTagGetMaxClockRate, rate, 2) || !rate[1]) return false;
    uint32_t set[3] = {mbox::kClockV3d, rate[1], 0};
    return d.firmware(d.firmware_ctx, mbox::kTagSetClockRate, set, 3);
}

} // namespace

bool power(Device& d, bool on) {
    if (!d.firmware) return false;
    if (!on) {
        const bool stopped = clock(d, false);
        return domain(d, false) && stopped;
    }
    return domain(d, true) && clock(d, true);
}

bool read_ident(Device& d) { return decode_ident(d.rd(reg::kIdent0), d.rd(reg::kIdent1), d.id); }

// Linux vc4_v3d.c vc4_v3d_init_hw and vc4_irq.c vc4_irq_enable
void hw_init(Device& d) {
    d.wr(reg::kVpmBase, 0); // all of the VPM for vertices, no user programs
    d.wr(reg::kBpoa, 0), d.wr(reg::kBpos, 0);
    d.wr(reg::kIntCtl, reg::kIrqs);
    d.wr(reg::kIntEna, reg::kIntFrameDone | reg::kIntFlushDone); // out of memory: once there is a block to offer
}

void quiesce(Device& d) {
    d.wr(reg::kIntDis, reg::kIrqs);
    d.wr(reg::kIntCtl, reg::kIrqs);
}

bool reset(Device& d) {
    ++d.resets;
    quiesce(d);
    if (!power(d, false) || !power(d, true) || !read_ident(d)) return false;
    hw_init(d);
    return true;
}

bool bo_alloc(Device& d, uint32_t bytes, Bo& out) { return pages_alloc(d, bytes, kRamEnd, out); }

bool bin_alloc(Device& d, uint32_t bytes, Bo& out) {
    constexpr uint32_t kWindow = 1u << 28, kTries = 8;
    auto inside = [](const Bo& b, uint32_t w) {
        const uint32_t at = b.gpu & (kRamEnd - 1);
        return at / kWindow == w && (at + b.bytes - 1) / kWindow == w;
    };
    const uint32_t from = d.bin_bos ? d.bin_window : 0, to = d.bin_bos ? d.bin_window : kRamEnd / kWindow - 1;
    for (uint32_t w = from; w <= to; ++w) {
        // memory outside the window stays taken until the search ends, or the next try gets the same
        Bo held[kTries];
        uint32_t n = 0;
        bool found = false;
        while (!found && n < kTries && pages_alloc(d, bytes, (w + 1) * kWindow, held[n])) found = inside(held[n++], w);
        if (found) out = held[--n], held[n] = {};
        for (uint32_t i = 0; i < n; ++i) bo_free(d, held[i]);
        if (found) return d.bin_window = w, ++d.bin_bos, true;
    }
    return false;
}

void bin_free(Device& d, Bo& bo) {
    if (bo.valid()) --d.bin_bos;
    bo_free(d, bo);
}

} // namespace fb::vc4
