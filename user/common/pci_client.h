// PCI bus bindings shared by boot services and the device manager.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "ring_client.h"

namespace usr {

// Match one complete driver field within a /dev/pci row.
inline bool pci_driver_is(const char* line, size_t len, const char* driver) {
    constexpr char key[] = " drv=";
    const size_t n = cstr_len(driver);
    for (size_t i = 0; i + sizeof(key) - 1 + n < len; ++i) {
        size_t j = 0;
        while (j < sizeof(key) - 1 && line[i + j] == key[j]) ++j;
        if (j != sizeof(key) - 1) continue;
        const char* name = line + i + j;
        for (size_t k = 0; k < n; ++k) if (name[k] != driver[k]) return false;
        return name[n] == ' ';
    }
    return false;
}

// The first seven bytes of the row are the PCI address BB:SS.F.
inline int32_t pci_bind(abi::IoRing& ring, const char* row, const char* driver, uint32_t pid) {
    char cmd[64] = "bind ";
    // "bind BB:SS.F " + name + space + 10 decimal digits + NUL
    if (13 + cstr_len(driver) + 1 + 10 >= sizeof(cmd)) return abi::kErrInval;
    for (size_t i = 0; i < 7; ++i) cmd[5 + i] = row[i];
    cmd[12] = ' ';
    size_t len = append_str(cmd, 13, driver);
    if (pid) {
        cmd[len++] = ' ';
        len = append_uint(cmd, len, pid);
    }
    const int32_t fd = p9_open(ring, "/dev/pci", abi::kOpenWrite);
    if (fd < 0) return fd;
    const int32_t rc = ring_call(ring, make_sqe(abi::OpCode::kWrite, static_cast<uint32_t>(fd),
                                                reinterpret_cast<uintptr_t>(cmd), len, 0, 117));
    ring_call(ring, make_sqe(abi::OpCode::kClose, static_cast<uint32_t>(fd), 0, 0, 0, 118));
    return rc;
}

} // namespace usr
