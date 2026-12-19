// PowerVR Rogue/BXE Phase 0 identification probe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/fb_drv.h"
#include "drivers/pvr-rogue/boot.h"
#include "drivers/pvr-rogue/pipe.h"
#include "drivers/pvr-rogue/raster.h"
#include "drivers/pvr-rogue/regs.h"
#include "drivers/pvr-rogue/rt.h"

namespace fb {
namespace {

struct ProbeState {
    uint32_t bvnc_lo = 0;
    uint32_t bvnc_hi = 0;
    uint32_t irq = 0;
    uint32_t mmio_size = 0;
    bool matched = false;
};

ProbeState g_probe{};
pvr::rogue::BootStatus g_boot{};

void append_text(gpu::Vec<char>& out, const char* s) {
    while (*s) (void)out.push(*s++);
}

void append_hex32(gpu::Vec<char>& out, uint32_t v) {
    append_text(out, "0x");
    for (int n = 28; n >= 0; n -= 4)
        (void)out.push("0123456789abcdef"[(v >> n) & 15u]);
}

void append_hex64(gpu::Vec<char>& out, uint64_t v) {
    append_text(out, "0x");
    for (int n = 60; n >= 0; n -= 4)
        (void)out.push("0123456789abcdef"[(v >> n) & 15u]);
}

void append_uint32(gpu::Vec<char>& out, uint32_t v) {
    char buf[24]{};
    const size_t n = usr::append_uint(buf, 0, v);
    (void)out.append(buf, n);
}

void append_key_hex(gpu::Vec<char>& out, const char* key, uint32_t v) {
    append_text(out, key);
    append_hex32(out, v);
}

void append_key_uint(gpu::Vec<char>& out, const char* key, uint32_t v) {
    append_text(out, key);
    append_uint32(out, v);
}

void status(FbDev* self, gpu::Vec<char>& out) {
    append_text(out, " pvr_bvnc_hi=");
    append_hex32(out, g_probe.bvnc_hi);
    append_text(out, " pvr_bvnc_lo=");
    append_hex32(out, g_probe.bvnc_lo);
    append_text(out, " pvr_bvnc_match=");
    (void)out.push(g_probe.matched ? '1' : '0');
    append_key_uint(out, " pvr_irq=", g_probe.irq);
    append_key_uint(out, " pvr_mmio_bytes=", g_probe.mmio_size);
    append_text(out, " pvr_boot=");
    append_text(out, pvr::rogue::boot_phase_name(g_boot.phase));
    if (g_boot.phase != pvr::rogue::BootPhase::kNoFirmware &&
        g_boot.phase != pvr::rogue::BootPhase::kNotAttempted) {
        append_key_uint(out, " pvr_fw_major=", g_boot.fw_major);
        append_key_uint(out, " pvr_fw_minor=", g_boot.fw_minor);
        append_key_uint(out, " pvr_fw_build=", g_boot.fw_build);
    }
    if (g_boot.phase == pvr::rogue::BootPhase::kBooted ||
        g_boot.phase == pvr::rogue::BootPhase::kBootTimeout) {
        append_key_uint(out, " pvr_fw_started=", g_boot.firmware_started);
        append_key_uint(out, " pvr_comp_updated=", g_boot.comp_updated);
        append_key_hex(out, " pvr_boot_stage=", g_boot.boot_stage);
        append_key_hex(out, " pvr_mips_irq=", g_boot.mips_irq_status);
        append_key_hex(out, " pvr_mips_exc=", g_boot.mips_exception_status);
        append_key_hex(out, " pvr_mips_unmapped=", g_boot.mips_unmapped_status);
        append_key_hex(out, " pvr_fw_state=", g_boot.conn_fw_state);
        append_key_hex(out, " pvr_os_state=", g_boot.conn_os_state);
        append_key_uint(out, " pvr_pow_state=", g_boot.pow_state);
    }
    if (g_boot.phase == pvr::rogue::BootPhase::kBooted) {
        append_key_hex(out, " pvr_fwproc=", g_boot.fw_processor_version);
        append_key_hex(out, " pvr_ddk=", g_boot.ddk_version);
        append_key_uint(out, " pvr_ddk_build=", g_boot.ddk_build);
        append_key_hex(out, " pvr_hw_bvnc_hi=", g_boot.comp_hw_bvnc_hi);
        append_key_hex(out, " pvr_hw_bvnc_lo=", g_boot.comp_hw_bvnc_lo);
        append_key_hex(out, " pvr_fw_bvnc_hi=", g_boot.comp_fw_bvnc_hi);
        append_key_hex(out, " pvr_fw_bvnc_lo=", g_boot.comp_fw_bvnc_lo);
        append_text(out, " pvr_shader_ok=");
        (void)out.push(g_boot.shader_ok ? '1' : '0');
        append_text(out, " pvr_shader_mem=");
        (void)out.push(g_boot.shader_mem_ok ? '1' : '0');
        append_key_uint(out, " pvr_shader_cli_bytes=", g_boot.shader_cli_bytes);
        append_key_uint(out, " pvr_shader_usc_bytes=", g_boot.shader_usc_bytes);
        append_text(out, " pvr_shader_cli_pa=");
        append_hex64(out, g_boot.shader_cli_pa);
        append_text(out, " pvr_shader_usc_pa=");
        append_hex64(out, g_boot.shader_usc_pa);
        append_text(out, " pvr_mmu_ready=");
        (void)out.push(g_boot.mmu_ready ? '1' : '0');
        append_key_uint(out, " pvr_mmu_pages=", g_boot.mmu_mapped_pages);
        append_text(out, " pvr_mmu_pc=");
        append_hex64(out, g_boot.mmu_pc_pa);
        append_text(out, " pvr_mmu_test_pa=");
        append_hex64(out, g_boot.mmu_test_pa);
        append_text(out, " pvr_mmu_cache=");
        append_text(out, g_boot.mmu_cache_ok ? "ok" : "fail");
        append_key_hex(out, " pvr_mmu_sync=", g_boot.mmu_cache_sync);
        append_key_uint(out, " pvr_mmu_cache_consumed=", g_boot.mmu_cache_consumed ? 1u : 0u);
        append_text(out, " pvr_irq_claimed=");
        (void)out.push(g_boot.irq_claim_rc == 0 ? '1' : '0');
        append_key_hex(out, " pvr_irq_enable=", g_boot.irq_enable);
        append_key_hex(out, " pvr_mts_dm0_irq=", g_boot.mts_dm0_irq);
        append_key_hex(out, " pvr_kccb_rtn=", g_boot.kccb_rtn);
        append_key_uint(out, " pvr_kccb_rd=", g_boot.kccb_read_offset);
        append_key_uint(out, " pvr_kccb_wr=", g_boot.kccb_write_offset);
        append_text(out, " pvr_health=");
        append_text(out, g_boot.kccb_ok ? "ok" : "fail");
        append_key_uint(out, " pvr_kccb_consumed=", g_boot.kccb_consumed ? 1u : 0u);
        append_key_uint(out, " pvr_irq_fired=", g_boot.irq_fired ? 1u : 0u);
        append_text(out, " pvr_kick=");
        append_text(out, g_boot.kick_ok ? "ok" : "fail");
        append_key_uint(out, " pvr_kick_submitted=", g_boot.kick_submitted ? 1u : 0u);
        append_key_uint(out, " pvr_kick_consumed=", g_boot.kick_consumed ? 1u : 0u);
        append_key_uint(out, " pvr_kick_slot=", g_boot.kick_slot);
        append_key_hex(out, " pvr_kick_rtn=", g_boot.kick_rtn);
        append_key_uint(out, " pvr_kick_cco_rd=", g_boot.kick_ccb_read);
        append_key_uint(out, " pvr_kick_cco_dep=", g_boot.kick_ccb_dep);
        append_key_hex(out, " pvr_kick_ufo=", g_boot.kick_ufo);
        append_key_uint(out, " pvr_kick_ms=", g_boot.kick_poll_ms);
        append_key_uint(out, " pvr_fwccb_drained=", g_boot.fwccb_drained);
        append_text(out, " pvr_clear=");
        append_text(out, g_boot.clear_ok ? "ok" : "fail");
        append_text(out, " pvr_clear_mmu=");
        append_text(out, g_boot.clear_mmu_ok ? "ok" : "fail");
        append_key_hex(out, " pvr_clear_word=", g_boot.clear_word0);
        append_key_uint(out, " pvr_clear_mismatch=", g_boot.clear_mismatches);
        append_key_hex(out, " pvr_clear_ufo=", g_boot.clear_ufo);
        append_key_uint(out, " pvr_clear_cco_rd=", g_boot.clear_ccb_read);
        append_key_uint(out, " pvr_clear_cco_dep=", g_boot.clear_ccb_dep);
        append_key_uint(out, " pvr_clear_ms=", g_boot.clear_poll_ms);
        append_text(out, " pvr_blit=");
        append_text(out, g_boot.blit_ok ? "ok" : "fail");
        append_text(out, " pvr_blit_mmu=");
        append_text(out, g_boot.blit_mmu_ok ? "ok" : "fail");
        append_key_hex(out, " pvr_blit_word=", g_boot.blit_word0);
        append_key_uint(out, " pvr_blit_mismatch=", g_boot.blit_mismatches);
        append_key_hex(out, " pvr_blit_ufo=", g_boot.blit_ufo);
        append_key_uint(out, " pvr_blit_cco_rd=", g_boot.blit_ccb_read);
        append_key_uint(out, " pvr_blit_cco_dep=", g_boot.blit_ccb_dep);
        append_key_uint(out, " pvr_blit_ms=", g_boot.blit_poll_ms);
        append_key_uint(out, " pvr_rt_clears=", pvr::rogue::rt::clear_count());
        append_key_uint(out, " pvr_rt_clear_fail=", pvr::rogue::rt::clear_failure_count());
        append_key_uint(out, " pvr_rt_clear_retry=", pvr::rogue::rt::clear_retry_count());
        append_key_uint(out, " pvr_raster_retry=", pvr::rogue::raster::retry_count());
        append_key_uint(out, " pvr_sys_used_kib=", static_cast<uint32_t>(self ? self->sys_used / 1024u : 0u));
        append_key_uint(out, " pvr_sys_limit_kib=", static_cast<uint32_t>(self ? self->sys_limit / 1024u : 0u));
    }
}

} // namespace

void attach_pvr_rogue(abi::IoRing& ring, FbDev& display) {
    for (uint32_t i = 0;; ++i) {
        abi::PlatformDevInfo info{};
        abi::Sqe map = usr::make_sqe(abi::OpCode::kDevMap, 0, reinterpret_cast<uintptr_t>(&info),
                                     sizeof(info), abi::kDevMapPlatform, 110);
        map.aux[0] = i;
        map.aux[1] = abi::kPlatformPvrRogue;
        const int32_t rc = usr::ring_call(ring, map);
        if (rc == abi::kErrNoEnt) return;
        if (rc != 0 || info.kind != abi::kPlatformPvrRogue) continue;
        if (info.mmio_va == 0 || info.mmio_size < pvr::rogue::kPbvncHi + sizeof(uint32_t)) {
            usr::KlogLine(ring).s("[pvr-rogue] invalid mmio mapping va=0x")
                .x(static_cast<uint32_t>(info.mmio_va >> 32), 8)
                .x(static_cast<uint32_t>(info.mmio_va), 8)
                .s(" size=0x").x(info.mmio_size, 8);
            continue;
        }

        asm volatile("fence iorw, iorw" ::: "memory");
        auto* const mmio = reinterpret_cast<volatile uint32_t*>(static_cast<uintptr_t>(info.mmio_va));
        const uint32_t lo = abi::le32_to_cpu(mmio[pvr::rogue::kPbvncLo / sizeof(uint32_t)]);
        const uint32_t hi = abi::le32_to_cpu(mmio[pvr::rogue::kPbvncHi / sizeof(uint32_t)]);
        const uint64_t bvnc = pvr::rogue::bvnc_from_id(lo, hi);

        g_probe.bvnc_lo = lo;
        g_probe.bvnc_hi = hi;
        g_probe.irq = info.irq;
        g_probe.mmio_size = info.mmio_size;
        g_probe.matched = bvnc == pvr::rogue::kExpectedBvnc;

        usr::KlogLine(ring).s("[pvr-rogue] pbvnc lo=0x").x(lo, 8).s(" hi=0x").x(hi, 8)
            .s(" bvnc=0x").x(static_cast<uint32_t>(bvnc >> 32), 8)
            .x(static_cast<uint32_t>(bvnc), 8)
            .s(" expected=0x").x(static_cast<uint32_t>(pvr::rogue::kExpectedBvnc >> 32), 8)
            .x(static_cast<uint32_t>(pvr::rogue::kExpectedBvnc), 8);
        display.hw_status = status;
        if (g_probe.matched) {
            display.hw_info = "pvr-rogue-detected";
            usr::KlogLine(ring).s("[pvr-rogue] detected BXE-4-32");
            pvr::rogue::boot_firmware(ring, static_cast<uintptr_t>(info.mmio_va),
                                      info.mmio_size, info.irq, g_boot);
            switch (g_boot.phase) {
                case pvr::rogue::BootPhase::kBooted:
                    if (pvr::rogue::runtime_self_test_passed() && pvr::rogue::rt::init(ring)) {
                        pvr::rogue::pipe_attach(display);
                    } else {
                        display.hw_info = "pvr-rogue-fw-booted";
                        usr::KlogLine(ring).s("[pvr-rogue] runtime self-test failed, pipe disabled");
                    }
                    break;
                case pvr::rogue::BootPhase::kNoFirmware:
                    display.hw_info = "pvr-rogue-no-firmware";
                    break;
                case pvr::rogue::BootPhase::kBadFirmware:
                    display.hw_info = "pvr-rogue-bad-firmware";
                    break;
                case pvr::rogue::BootPhase::kNoMemory:
                    display.hw_info = "pvr-rogue-no-memory";
                    break;
                case pvr::rogue::BootPhase::kBootTimeout:
                    display.hw_info = "pvr-rogue-boot-timeout";
                    break;
                case pvr::rogue::BootPhase::kNotAttempted:
                case pvr::rogue::BootPhase::kError:
                    display.hw_info = "pvr-rogue-boot-error";
                    break;
            }
            return;
        }
        display.hw_info = "pvr-rogue-unknown";
        usr::KlogLine(ring).s("[pvr-rogue] BVNC mismatch, probe only");
    }
}

} // namespace fb
