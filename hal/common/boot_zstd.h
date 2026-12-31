// Boot modules that are zstd frames in the image (BOOT_ZST_DIR in the Makefile), unpacked before the kernel starts
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "../../user/common/decompress.h"
#include "boot_frames.h"

namespace hal {

// False if the module is no zstd frame; *size is 0 if the frame has no content size.
inline bool zstd_content_size(const uint8_t* p, size_t len, uint64_t* size) {
    *size = 0;
    if (len < 6u || abi::rd_le32(p) != 0xFD2FB528u) return false;
    const uint8_t fhd = p[4], fcs = fhd >> 6, single = fhd >> 5 & 1u;
    const size_t at = 5u + (single ? 0u : 1u) + (fhd & 3u ? 1u << ((fhd & 3u) - 1u) : 0u);
    const size_t bytes = fcs ? 1u << fcs : single;
    if (!bytes || at + bytes > len) return true;
    uint64_t v = 0;
    for (size_t i = 0; i < bytes; ++i) v |= static_cast<uint64_t>(p[at + i]) << (8u * i);
    *size = bytes == 2u ? v + 256u : v;
    return true;
}

// Sets unpacked[i] for each of the n modules that is a frame. memory.take(size) gives an address or 0, memory.give(at, size) has
// it back. A module that cannot be unpacked is dropped and has no data: it is missing, not a broken ELF.
template <class Memory, class Report>
void unpack_boot_modules(const BootModule* packed, BootModule* unpacked, uint32_t n, Memory&& memory, Report report) {
    for (uint32_t i = 0; i < n; ++i) {
        const char* const name = packed[i].name;
        BootModule& m = unpacked[i];
        if (const uint32_t first = frame_entry(packed, i); first != i) { // an alias shares the copy
            if (unpacked[first].name) m = BootModule{name, unpacked[first].data, unpacked[first].size};
            continue;
        }
        uint64_t size = 0;
        if (!zstd_content_size(packed[i].data, packed[i].size, &size)) continue;
        m = BootModule{name, nullptr, 0};
        const uintptr_t to = size ? memory.take(size) : 0u;
        size_t out = 0;
        if (to && usr::decompress_zstd(packed[i].data, packed[i].size, reinterpret_cast<uint8_t*>(to), size, &out, true) && out == size) {
            m.data = reinterpret_cast<const uint8_t*>(to), m.size = size;
            continue;
        }
        if (to) memory.give(to, size);
        report("krnl: boot module "), report(name), report(" dropped, cannot unpack it: ");
        report(!size ? "no content size\n" : !to ? "no memory\n" : "corrupt frame\n");
    }
}

} // namespace hal
