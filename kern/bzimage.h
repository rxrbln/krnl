// Validation of the x86 images built by scripts/mk_bzimage{32,64}.py and relocation of the 64-bit one.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "adler32.h"
#include "hw/linux_boot.h"
#include "kern/mem.h"

namespace kern::bzimage {

constexpr uint32_t kSetup = 0x600;
constexpr uint32_t kBase = 0x100000;
constexpr uint32_t kManifest = kSetup + 0x80;

inline bool equal(const uint8_t* p, const void* expected, size_t len) {
    const auto* bytes = static_cast<const uint8_t*>(expected);
    for (size_t i = 0; i < len; ++i)
        if (p[i] != bytes[i]) return false;
    return true;
}

inline uint32_t word(const uint8_t* p) {
    uint32_t value;
    memcpy(&value, p, sizeof(value));
    return value;
}

// The setup header and the end of the image in memory, which both formats have
inline bool header_ok(const uint8_t* image, uint32_t len, uint32_t image_end) {
    if (len <= kSetup + 0x1000 || len > (128u << 20)) return false;
    const uint32_t bytes = len - kSetup;
    return image[hw::kHdrSetupSects] == 2 && image[hw::kHdrBootFlag] == 0x55 && image[hw::kHdrBootFlag + 1u] == 0xaa &&
           word(image + hw::kHdrMagic) == hw::kHdrMagicValue && word(image + hw::kHdrSysSize) == (bytes + 15) / 16 &&
           word(image + kManifest + 8) == image_end && image_end >= kBase + bytes && !(image_end & 4095);
}

inline bool checksum_ok(uint8_t* image, uint32_t len) {
    uint8_t* at = image + kManifest + 16;
    const uint32_t checksum = word(at);
    memset(at, 0, sizeof(checksum));
    const bool ok = checksum == adler32(image, len);
    memcpy(at, &checksum, sizeof(checksum));
    return ok;
}

// The 32-bit image runs only at kBase.
inline bool valid32(uint8_t* image, uint32_t len, uint32_t image_end) {
    if (!header_ok(image, len, image_end)) return false;
    const uint32_t bytes = len - kSetup, entry = word(image + hw::kHdrCode32);
    return entry >= kBase + 0x80 && entry < kBase + bytes && equal(image + kManifest, "KRNLFB32", 8) &&
           word(image + kManifest + 12) == bytes && checksum_ok(image, len);
}

// Check accidental corruption of both setup and payload before stopping devices.
inline bool valid(uint8_t* image, uint32_t len, uint32_t image_end) {
    if (!header_ok(image, len, image_end)) return false;
    const uint32_t bytes = len - kSetup;
    const uint32_t entry = word(image + hw::kHdrCode32);
    if (entry < kBase + 0x1000 || entry >= kBase + bytes) return false;

    const uint8_t* manifest = image + kManifest;
    if (!equal(manifest, "KRNLFB01", 8)) return false;

    // Match the BSS range actually used by bzimage_entry_32.
    const uint32_t offset = word(manifest + 12);
    if (offset < 0x1000 || offset > bytes - 32) return false;
    const uint64_t expected[] = {0x4B524E4C425A3634ULL, (kBase + bytes + 3u) & ~3u, image_end, image_end};
    if (!equal(image + kSetup + offset, expected, sizeof(expected))) return false;
    return checksum_ok(image, len);
}

// Apply linker fixups to the private copy only. The PE directory contains
// 32-bit addresses in the entry stub and 64-bit pointers in the kernel.
inline bool relocate(uint8_t* image, uint32_t len, uint32_t base) {
    const uint32_t bytes = len - kSetup;
    const auto* manifest = image + kManifest;
    const uint32_t meta = word(manifest + 12);
    const uint32_t table = word(manifest + 20), size = word(manifest + 24);
    if (table < 4096 || table > bytes || size < 8 || size > bytes - table) return false;
    uint8_t* payload = image + kSetup;
    const uint32_t delta = base - kBase;
    for (uint32_t pos = table; pos < table + size;) {
        const uint32_t left = table + size - pos;
        if (left < 8) return false;
        const uint32_t page = word(payload + pos), block = word(payload + pos + 4);
        if (block < 8 || block > left || (block & 3) || (page & 4095)) return false;
        for (uint32_t i = 8; i < block; i += 2) {
            uint16_t item;
            memcpy(&item, payload + pos + i, sizeof(item));
            const uint32_t type = item >> 12;
            if (!type) continue;
            const uint32_t at = page | (item & 4095);
            if (type != 3 && type != 10) return false;
            const size_t width = type == 3 ? 4 : 8;
            if (at < 4096 || at > table - width) return false;
            uint64_t value = 0;
            memcpy(&value, payload + at, width);
            value += delta;
            memcpy(payload + at, &value, width);
        }
        pos += block;
    }
    // The packager writes these addresses after linking, so they have no fixups.
    for (uint32_t i = 1; i <= 3; ++i) {
        auto* field = payload + meta + i * 8;
        const uint64_t value = uint64_t{word(field)} + delta;
        memcpy(field, &value, sizeof(value));
    }
    return true;
}

} // namespace kern::bzimage
