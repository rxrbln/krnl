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
    uint32_t shader_cli_bytes = 0;
    uint32_t shader_usc_bytes = 0;
    uint32_t shader_cli_pages = 0;
    uint32_t shader_usc_pages = 0;
    uint64_t shader_cli_pa = 0;
    uint64_t shader_usc_pa = 0;
    bool shader_mem_ok = false;
    bool mmu_ready = false;
    uint32_t mmu_mapped_pages = 0;
    uint64_t mmu_pc_pa = 0;
    uint64_t mmu_pd_pa = 0;
    uint64_t mmu_pt_pa = 0;
    uint64_t mmu_test_pa = 0;
    uint32_t mmu_cache_slot = 0;
    uint32_t mmu_cache_rtn = 0;
    uint32_t mmu_cache_poll_ms = 0;
    uint32_t mmu_cache_sync = 0;
    bool mmu_cache_consumed = false;
    bool mmu_cache_ok = false;
    int32_t irq_claim_rc = 0;
    uint32_t irq_enable = 0;
    uint32_t mts_dm0_irq = 0;
    uint32_t irq_status_before = 0;
    uint32_t irq_status_after = 0;
    uint32_t kccb_slot = 0;
    uint32_t kccb_rtn = 0;
    uint32_t kccb_write_offset = 0;
    uint32_t kccb_read_offset = 0;
    uint32_t kccb_irq_polls = 0;
    uint32_t kccb_poll_ms = 0;
    bool kccb_ok = false;
    bool kccb_consumed = false;
    bool irq_fired = false;
    bool kick_ok = false;
    bool kick_submitted = false;
    bool kick_consumed = false;
    uint32_t kick_slot = 0;
    uint32_t kick_rtn = 0;
    uint32_t kick_ccb_read = 0;
    uint32_t kick_ccb_dep = 0;
    uint32_t kick_ufo = 0;
    uint32_t kick_poll_ms = 0;
    bool clear_ok = false;
    bool clear_submitted = false;
    bool clear_consumed = false;
    bool clear_mmu_ok = false;
    uint32_t clear_slot = 0;
    uint32_t clear_rtn = 0;
    uint32_t clear_ufo = 0;
    uint32_t clear_poll_ms = 0;
    uint32_t clear_word0 = 0;
    uint32_t clear_mismatches = 0;
    uint32_t clear_ccb_read = 0;
    uint32_t clear_ccb_dep = 0;
    uint32_t clear_mmu_sync = 0;
    bool blit_ok = false;
    bool blit_mmu_ok = false;
    uint32_t blit_mmu_sync = 0;
    uint32_t blit_slot = 0;
    uint32_t blit_rtn = 0;
    uint32_t blit_ufo = 0;
    uint32_t blit_poll_ms = 0;
    uint32_t blit_word0 = 0;
    uint32_t blit_mismatches = 0;
    uint32_t blit_ccb_read = 0;
    uint32_t blit_ccb_dep = 0;
    uint32_t fwccb_drained = 0;
};

const char* boot_phase_name(BootPhase phase);
void boot_firmware(abi::IoRing& ring, uintptr_t mmio_va, uint32_t mmio_size, uint32_t irq, BootStatus& status);

// Snapshot of the booted device handed to the persistent runtime.
struct RogueDevice {
    uintptr_t mmio_va = 0;
    uint32_t mmio_size = 0;
    uint32_t irq = 0;
    uint8_t* aux = nullptr;
    uint64_t aux_pa = 0;
    uint32_t aux_bytes = 0;
    uint8_t* kccb_ctl = nullptr;
    uint8_t* kccb = nullptr;
    uint8_t* kccb_rtn = nullptr;
    uint8_t* fwccb_ctl = nullptr;
    uint8_t* fwccb = nullptr;
    uint8_t* client_ccb = nullptr;
    uint8_t* client_ccb_ctl = nullptr;
    uint8_t* mmu_pc = nullptr;
    uint64_t mmu_pc_pa = 0;
    uint32_t mmu_pc_bytes = 0;
    uint8_t* mmu_pds_pt = nullptr;
    uint8_t* mmu_usc_pt = nullptr;
    uint8_t* pds = nullptr;
    uint64_t pds_pa = 0;
    uint32_t pds_bytes = 0;
    uint8_t* usc_eot = nullptr;
    uint64_t usc_eot_pa = 0;
    uint32_t usc_eot_bytes = 0;
    uint8_t* shader_cli = nullptr;
    uint64_t shader_cli_pa = 0;
    uint32_t shader_cli_pages = 0;
    uint8_t* shader_usc = nullptr;
    uint64_t shader_usc_pa = 0;
    uint32_t shader_usc_pages = 0;
};

const RogueDevice* rogue_device();
bool rogue_kccb_submit(abi::IoRing& ring, const uint8_t* cmd, uint32_t len,
                       uint32_t timeout_ms, uint32_t* slot, uint32_t* rtn);
void rogue_fwccb_drain(abi::IoRing& ring);
uint32_t rogue_reset_count();
uint32_t boot_fw_data32(uint32_t mips_va);
bool runtime_self_test_passed();

} // namespace pvr::rogue
