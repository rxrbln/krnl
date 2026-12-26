// VideoCore IV V3D device: power, identification, registers and memory
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/ring.h"
#include "drivers/bcm-vc4/regs.h"

namespace fb {
struct FbDev;
}

namespace fb::vc4 {

constexpr uint32_t kRamEnd = 0x40000000u; // physical addresses of RAM lie below, the bits above select the bus alias

// Physically contiguous pages, mapped write-combining: the V3D has no MMU and does not snoop the CPU caches
struct Bo {
    uint8_t* cpu = nullptr;
    uint32_t gpu = 0; // bus address with the alias
    uint32_t bytes = 0;
    uint32_t shm = 0;
    bool valid() const { return cpu != nullptr; }
};

// One property of the firmware: `words` values go in and come back
using Firmware = bool (*)(void* ctx, uint32_t tag, uint32_t* values, uint32_t words);

struct Device {
    abi::IoRing* ring = nullptr;
    FbDev* display = nullptr;
    uintptr_t win = 0;
    uint32_t irq = 0;
    bool irq_claimed = false, ready = false;
    uint32_t alias = 0; // of RAM on the bus
    Firmware firmware = nullptr;
    void* firmware_ctx = nullptr;
    Ident id;
    uint32_t bin_window = 0, bin_bos = 0; // 256 MiB window all binner memory lies in, valid while there is some
    uint32_t resets = 0;

    uint32_t rd(uint32_t r) const;
    void wr(uint32_t r, uint32_t v) const;
    uint64_t now_us() const;
};

// Clock and power domain, both of the firmware
bool power(Device& d, bool on);
// Reads the identification only; false if there is no V3D of version 2
bool read_ident(Device& d);
void hw_init(Device& d);
// Power cycle: jobs in flight are lost
bool reset(Device& d);
void quiesce(Device& d);
void log_ident(const Device& d);
void report(const Device& d, const char* what, uint32_t a, uint32_t b);
void report(const Device& d, const char* what);
// Sleeps until an interrupt of the V3D, at most ms
void pause(Device& d, uint32_t ms);
// Keeps the clients of gpu-srv waiting for a reply
void still_working(Device& d);
void write_barrier();
void read_barrier();

bool bo_alloc(Device& d, uint32_t bytes, Bo& out);
// The GPU must be done with it
void bo_free(Device& d, Bo& bo);
// Memory of the binner: tile lists hold 28-bit addresses, all of it has to be in one 256 MiB window
bool bin_alloc(Device& d, uint32_t bytes, Bo& out);
void bin_free(Device& d, Bo& bo);
// Contiguous pages with physical addresses below `below` (at most kRamEnd)
bool pages_alloc(Device& d, uint32_t bytes, uint32_t below, Bo& out);

} // namespace fb::vc4
