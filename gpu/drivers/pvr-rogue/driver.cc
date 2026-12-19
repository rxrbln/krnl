// PowerVR Rogue/BXE Phase 0 identification probe
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "abi/platform.h"
#include "common/klog.h"
#include "drivers/fb_drv.h"
#include "drivers/pvr-rogue/boot.h"
#include "drivers/pvr-rogue/regs.h"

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

void status(FbDev*, gpu::Vec<char>& out) {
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
                    display.hw_info = "pvr-rogue-fw-booted";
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
