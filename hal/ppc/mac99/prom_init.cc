// PowerPC 32-bit Mac99: the Open Firmware device tree flattened into memory Open Firmware claims for it
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// start.S calls hal_prom_init while Open Firmware still runs, at the address the loader put the kernel, before it
// relocates the kernel and leaves Open Firmware. Built position independent: start.S moves this file's GOT to the
// load address around the call; nothing outside this file is called.

#include <stddef.h>
#include <stdint.h>

#include "../../common/ofw_claim.h"

// For hal_main; in .data, which start.S carries along when it relocates the kernel (.bss is cleared after)
extern "C" {
__attribute__((section(".data"))) uint32_t hal_prom_fdt_phys = 0;
__attribute__((section(".data"))) uint32_t hal_prom_fdt_size = 0;
__attribute__((section(".data"))) uint32_t hal_prom_fdt_tried = 0; // largest buffer tried, 0: no device tree
}

// of: the client interface entry; [kern_lo, kern_hi): where start.S puts the kernel and its stacks
extern "C" void hal_prom_init(uint32_t of, uint32_t kern_lo, uint32_t kern_hi) {
    using OfEntry = void (*)(uint32_t* args);
    const OfEntry entry = reinterpret_cast<OfEntry>(static_cast<uintptr_t>(of));
    // Below 128 MiB (in the first BAT of the kernel), above the vectors and start.S's relocation trampoline at 0x4000
    const hal::ofw::ClaimRange range{0x5000u, 128u << 20, kern_lo, kern_hi};
    const hal::ofw::ClaimedTree t =
        hal::ofw::flatten_claimed<uint32_t>([entry](uint32_t* a) { entry(a); }, kern_hi, range);
    hal_prom_fdt_phys = static_cast<uint32_t>(t.base), hal_prom_fdt_size = t.size, hal_prom_fdt_tried = t.tried;
}
