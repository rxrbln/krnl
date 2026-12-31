// Run-time abstraction services (RTAS) of a PAPR partition under QEMU or KVM, which take them as a hypercall
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/calendar.h"
#include "abi/endian.h"
#include "hal/fdt.h"
#include "papr_hcall.h"

namespace hal::papr {

struct Rtas {
    static constexpr uint64_t kHRtas = 0xF000u;

    uint32_t read_config = 0, write_config = 0, power_off = 0, reboot = 0, get_time = 0, set_time = 0; // tokens, 0 without

    void discover(const hal::fdt::Node& n) { // for each node of the tree
        if (n.depth != 1 || !hal::fdt::detail::str_eq(n.name, "rtas")) return;
        read_config = n.prop_u32("ibm,read-pci-config");
        write_config = n.prop_u32("ibm,write-pci-config");
        power_off = n.prop_u32("power-off");
        reboot = n.prop_u32("system-reboot");
        get_time = n.prop_u32("get-time-of-day");
        set_time = n.prop_u32("set-time-of-day");
    }

    // The first result is the status. The kernel runs in real mode, so its pointers are physical addresses.
    template <uint32_t kOut, typename... In> static bool call(uint32_t token, uint32_t (&out)[kOut], In... in) {
        const uint32_t head[] = {token, sizeof...(In), kOut, static_cast<uint32_t>(in)...};
        constexpr uint32_t kHead = 3 + sizeof...(In);
        alignas(8) uint32_t cells[kHead + kOut]{};
        for (uint32_t i = 0; i < kHead; ++i) cells[i] = abi::cpu_to_be32(head[i]);
        if (!token || hcall(kHRtas, reinterpret_cast<uintptr_t>(cells)) != 0) return false;
        for (uint32_t i = 0; i < kOut; ++i) out[i] = abi::be32_to_cpu(cells[kHead + i]);
        return out[0] == 0;
    }

    static uint32_t config_address(uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) {
        return (offset & 0xF00u) << 20 | uint32_t{bus} << 16 | uint32_t{slot} << 11 | uint32_t{func} << 8 | (offset & 0xFCu);
    }
    uint32_t pci_read32(uint64_t bridge, uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset) const {
        uint32_t out[2];
        return call(read_config, out, config_address(bus, slot, func, offset), bridge >> 32, bridge, 4) ? out[1] : 0xFFFFFFFFu;
    }
    void pci_write32(uint64_t bridge, uint8_t bus, uint8_t slot, uint8_t func, uint16_t offset, uint32_t v) const {
        uint32_t out[1];
        (void)call(write_config, out, config_address(bus, slot, func, offset), bridge >> 32, bridge, 4, v);
    }

    uint64_t unix_secs() const {
        uint32_t t[8];
        return call(get_time, t) ? abi::civil_to_unix(t[1], t[2], t[3], t[4], t[5], t[6]) : 0;
    }
    void set_unix_secs(uint64_t secs) const {
        const abi::CivilTime t = abi::unix_to_civil(secs);
        uint32_t out[1];
        (void)call(set_time, out, t.year, t.month, t.day, t.hour, t.min, t.sec, 0);
    }
};

} // namespace hal::papr
