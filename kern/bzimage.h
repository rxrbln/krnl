// Validation and relocation of the x86_64 image built by scripts/mk_bzimage64.py.
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include <stddef.h>
#include <stdint.h>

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
    __builtin_memcpy(&value, p, sizeof(value));
    return value;
}

// Check accidental corruption of both setup and payload before stopping devices.
inline uint32_t adler32(const uint8_t* data, uint32_t len) {
    uint32_t a = 1, b = 0;
    while (len) {
        const uint32_t count = len > 4096 ? 4096 : len; // keep the partial sums within uint32_t
        for (uint32_t i = 0; i < count; ++i) {
            a += *data++;
            b += a;
        }
        a %= 65521;
        b %= 65521;
        len -= count;
    }
    return (b << 16) | a;
}

inline bool valid(uint8_t* image, uint32_t len, uint32_t image_end) {
    if (len <= kSetup + 0x1000 || len > (128u << 20)) return false;
    const uint32_t bytes = len - kSetup;
    if (image[0x1f1] != 2 || image[0x1fe] != 0x55 || image[0x1ff] != 0xaa ||
        !equal(image + 0x202, "HdrS", 4) || word(image + 0x1f4) != (bytes + 15) / 16) return false;
    const uint32_t entry = word(image + 0x214);
    if (entry < kBase + 0x1000 || entry >= kBase + bytes) return false;

    uint8_t* manifest = image + kManifest;
    if (!equal(manifest, "KRNLFB01", 8) || word(manifest + 8) != image_end ||
        image_end < kBase + bytes || (image_end & 4095)) return false;

    // Match the BSS range actually used by bzimage_entry_32.
    const uint32_t offset = word(manifest + 12);
    if (offset < 0x1000 || offset > bytes - 32) return false;
    const uint64_t expected[] = {0x4B524E4C425A3634ULL, (kBase + bytes + 3u) & ~3u, image_end, image_end};
    if (!equal(image + kSetup + offset, expected, sizeof(expected))) return false;

    const uint32_t checksum = word(manifest + 16);
    __builtin_memset(manifest + 16, 0, sizeof(checksum));
    const bool ok = checksum == adler32(image, len);
    __builtin_memcpy(manifest + 16, &checksum, sizeof(checksum));
    return ok;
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
            __builtin_memcpy(&item, payload + pos + i, sizeof(item));
            const uint32_t type = item >> 12;
            if (!type) continue;
            const uint32_t at = page | (item & 4095);
            if (type != 3 && type != 10) return false;
            const size_t width = type == 3 ? 4 : 8;
            if (at < 4096 || at > table - width) return false;
            uint64_t value = 0;
            __builtin_memcpy(&value, payload + at, width);
            value += delta;
            __builtin_memcpy(payload + at, &value, width);
        }
        pos += block;
    }
    // The packager writes these addresses after linking, so they have no fixups.
    for (uint32_t i = 1; i <= 3; ++i) {
        auto* field = payload + meta + i * 8;
        const uint64_t value = uint64_t{word(field)} + delta;
        __builtin_memcpy(field, &value, sizeof(value));
    }
    return true;
}

} // namespace kern::bzimage
