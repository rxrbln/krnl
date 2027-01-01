// Apple Silicon CPU cluster DVFS (P-state & PLL) controller driver library
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"
#include "apple_rtkit.h"

namespace apple {

// Apple Silicon cluster DVFS register offsets.
inline constexpr uintptr_t kDvfsRegCmd         = 0x20u;
inline constexpr uintptr_t kDvfsRegLastChgTime = 0x38u;
inline constexpr uintptr_t kDvfsRegStatus      = 0x50u;
inline constexpr uintptr_t kDvfsRegPllStatus   = 0xC0u;
inline constexpr uintptr_t kDvfsRegPllFactor   = 0xC8u;

// APPLE_DVFS_CMD (0x20) bitfields.
inline constexpr uint64_t kDvfsCmdBusy     = uint64_t{1} << 31;
inline constexpr uint64_t kDvfsCmdSet      = uint64_t{1} << 25;
inline constexpr uint32_t kDvfsCmdPs1Shift = 0u;
inline constexpr uint64_t kDvfsCmdPs1Mask  = 0x1Fu;
inline constexpr uint32_t kDvfsCmdPs2Shift = 12u;
inline constexpr uint64_t kDvfsCmdPs2Mask  = 0x0Fu;

// APPLE_DVFS_PLL_STATUS (0xC0) & APPLE_DVFS_PLL_FACTOR (0xC8) bitfields.
inline constexpr uint64_t kDvfsPllLockBit   = uint64_t{1} << 0;
inline constexpr uint32_t kDvfsPllMultShift = 16u;
inline constexpr uint32_t kDvfsPllMultMask  = 0xFFFFu;
inline constexpr uint32_t kDvfsPllDivMask   = 0xFFFFu;

// Standard 24 MHz reference oscillator on Apple Silicon SoCs.
inline constexpr uint64_t kDvfsDefaultRefHz = 24'000'000ULL;

enum class DvfsVariant : uint8_t {
    kM1     = 0, // t8103 / t6000: 4-bit CUR_PS[7:4] / TGT_PS[3:0] (shift 4, max P-state 15)
    kM2Plus = 1, // t8112..t8142 (M2/M3/M4/M5): 5-bit CUR_PS[9:5] / TGT_PS[4:0] (shift 5, max P-state 31)
};

struct DvfsLayout {
    uint8_t cur_shift;
    uint8_t tgt_shift;
    uint8_t ps_mask;
    uint8_t max_pstate;
};

inline constexpr DvfsLayout kDvfsLayoutM1     {4u, 0u, 0x0Fu, 15u};
inline constexpr DvfsLayout kDvfsLayoutM2Plus {5u, 0u, 0x1Fu, 31u};

inline DvfsVariant dvfs_variant_from_compat(const char* compat) {
    if (!compat) return DvfsVariant::kM1;
    if (detail::str_eq(compat, "apple,t8112-cluster-cpufreq") ||
        detail::str_eq(compat, "apple,t6020-cluster-cpufreq") ||
        detail::str_eq(compat, "apple,t8122-cluster-cpufreq") ||
        detail::str_eq(compat, "apple,t6030-cluster-cpufreq") ||
        detail::str_eq(compat, "apple,t8132-cluster-cpufreq") ||
        detail::str_eq(compat, "apple,t6040-cluster-cpufreq") ||
        detail::str_eq(compat, "apple,t8142-cluster-cpufreq") ||
        detail::str_eq(compat, "apple,t6050-cluster-cpufreq")) {
        return DvfsVariant::kM2Plus;
    }
    return DvfsVariant::kM1;
}

// Host-testable Apple Silicon CPU cluster DVFS controller.
class ClusterDvfs {
public:
    bool init(uintptr_t mmio_base, DvfsVariant variant = DvfsVariant::kM1,
              uint64_t ref_hz = kDvfsDefaultRefHz, const MmioOps* ops = nullptr) {
        _variant = variant;
        _layout = (variant == DvfsVariant::kM2Plus) ? kDvfsLayoutM2Plus : kDvfsLayoutM1;
        _ref_hz = ref_hz ? ref_hz : kDvfsDefaultRefHz;

        if (ops && ops->read64 && ops->write64) {
            _ops = *ops;
        } else {
            if (!mmio_base) return _ready = false;
            _ops.ctx = reinterpret_cast<void*>(mmio_base);
            _ops.read32 = detail::hw_r32;
            _ops.write32 = detail::hw_w32;
            _ops.read64 = detail::hw_r64;
            _ops.write64 = detail::hw_w64;
            _ops.delay_us = ops ? ops->delay_us : nullptr;
        }
        _ready = true;
        return true;
    }

    bool init(uintptr_t mmio_base, const char* compat,
              uint64_t ref_hz = kDvfsDefaultRefHz, const MmioOps* ops = nullptr) {
        return init(mmio_base, dvfs_variant_from_compat(compat), ref_hz, ops);
    }

    bool ready() const { return _ready; }
    DvfsVariant variant() const { return _variant; }
    uint8_t max_pstate() const { return _layout.max_pstate; }
    uint64_t ref_hz() const { return _ref_hz; }

    bool busy() const {
        if (!_ready) return false;
        return (_ops.read64(_ops.ctx, kDvfsRegCmd) & kDvfsCmdBusy) != 0u;
    }

    uint8_t current_pstate() const {
        if (!_ready) return 0u;
        const uint64_t st = _ops.read64(_ops.ctx, kDvfsRegStatus);
        return static_cast<uint8_t>((st >> _layout.cur_shift) & _layout.ps_mask);
    }

    uint8_t target_pstate() const {
        if (!_ready) return 0u;
        const uint64_t st = _ops.read64(_ops.ctx, kDvfsRegStatus);
        return static_cast<uint8_t>((st >> _layout.tgt_shift) & _layout.ps_mask);
    }

    bool set_pstate_dual(uint8_t ps1, uint8_t ps2, uint32_t max_spins = 100000u) {
        if (!_ready || ps1 > _layout.max_pstate) return false;
        if (!wait_idle(max_spins)) return false;

        // Only M1 duplicates the request in PS2. Other command fields
        // belong to firmware and must survive a frequency change.
        uint64_t cmd = _ops.read64(_ops.ctx, kDvfsRegCmd);
        if (cmd & kDvfsCmdBusy) return false;
        cmd = (cmd & ~(kDvfsCmdPs1Mask << kDvfsCmdPs1Shift)) | kDvfsCmdSet | (uint64_t{ps1} << kDvfsCmdPs1Shift);
        if (_variant == DvfsVariant::kM1)
            cmd = (cmd & ~(kDvfsCmdPs2Mask << kDvfsCmdPs2Shift)) | ((uint64_t{ps2} & kDvfsCmdPs2Mask) << kDvfsCmdPs2Shift);
        _ops.write64(_ops.ctx, kDvfsRegCmd, cmd);
        io_barrier();
        return wait_idle(max_spins);
    }

    bool set_pstate(uint8_t pstate, uint32_t max_spins = 100000u) {
        return set_pstate_dual(pstate, static_cast<uint8_t>(pstate & kDvfsCmdPs2Mask), max_spins);
    }

    uint64_t pll_status() const {
        if (!_ready) return 0u;
        return _ops.read64(_ops.ctx, kDvfsRegPllStatus);
    }

    bool pll_locked() const {
        return (pll_status() & kDvfsPllLockBit) != 0u;
    }

    uint64_t read_pll_hz() const {
        if (!_ready) return 0u;
        const uint64_t factor = _ops.read64(_ops.ctx, kDvfsRegPllFactor);
        const uint64_t mult = (factor >> kDvfsPllMultShift) & kDvfsPllMultMask;
        const uint64_t div  = factor & kDvfsPllDivMask;
        if (mult == 0u) return 0u;
        return (_ref_hz * mult) / (div ? div : 1u);
    }

    uint64_t last_change_ticks() const {
        if (!_ready) return 0u;
        return _ops.read64(_ops.ctx, kDvfsRegLastChgTime);
    }

private:
    bool wait_idle(uint32_t max_spins) const {
        for (uint32_t i = 0; i < max_spins; ++i) {
            if ((_ops.read64(_ops.ctx, kDvfsRegCmd) & kDvfsCmdBusy) == 0u) return true;
            if (_ops.delay_us) _ops.delay_us(_ops.ctx, 1u);
            else spin_pause();
        }
        return false;
    }

    DvfsVariant _variant = DvfsVariant::kM1;
    DvfsLayout  _layout  = kDvfsLayoutM1;
    MmioOps     _ops{};
    uint64_t    _ref_hz  = kDvfsDefaultRefHz;
    bool        _ready   = false;
};

} // namespace apple
