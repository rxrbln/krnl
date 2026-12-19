// PowerVR Rogue (BXE-4-32, JH7110) firmware boot status and entry point
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include <stdint.h>

namespace pvr::rogue {

enum class BootPhase : uint8_t {
    kNotAttempted = 0,
    kNoFirmware,
    kBadFirmware,
    kNoMemory,
    kBootTimeout,
    kBooted,
    kError,
};

struct BootStatus {
    BootPhase phase = BootPhase::kNotAttempted;
    uint32_t fw_major = 0;
    uint32_t fw_minor = 0;
    uint32_t fw_build = 0;
    uint32_t fw_processor_version = 0;
    uint32_t ddk_version = 0;
    uint32_t ddk_build = 0;
    uint32_t build_options = 0;
    uint32_t conn_os_state = 0;
    uint32_t conn_fw_state = 0;
    uint32_t comp_updated = 0;
    uint32_t firmware_started = 0;
    uint32_t comp_hw_bvnc_lo = 0;
    uint32_t comp_hw_bvnc_hi = 0;
    uint32_t comp_fw_bvnc_lo = 0;
    uint32_t comp_fw_bvnc_hi = 0;
    uint32_t firmware_timestamp = 0;
    uint32_t pow_state = 0;
    uint32_t mips_irq_status = 0;
    uint32_t mips_exception_status = 0;
    uint32_t mips_unmapped_status = 0;
    uint32_t boot_stage = 0;
    uint32_t fw_error_state = 0;
    uint32_t fw_error_epc = 0;
    uint32_t fw_cause = 0;
    uint32_t fw_sync = 0;
    uint32_t shader_version = 0;
    uint32_t shader_bytes = 0;
    bool shader_ok = false;
};

const char* boot_phase_name(BootPhase phase);
void boot_firmware(abi::IoRing& ring, uintptr_t mmio_va, uint32_t mmio_size, uint32_t irq, BootStatus& status);

} // namespace pvr::rogue
