// VESA BIOS Extension 2.0: structures of INT 10h, AH=4Fh, for virtual machines
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"

#include <stdint.h>

namespace hw {

struct [[gnu::packed]] VbeInfo {
    char     signature[4]; // "VESA"; a caller that knows 2.0 has "VBE2" here and room for 512 bytes
    abi::Le<uint16_t> version;
    abi::Le<uint16_t> oem[2]; // far pointers
    abi::Le<uint32_t> capabilities;
    abi::Le<uint16_t> modes[2];
    abi::Le<uint16_t> memory; // in 64 KiB
    // From here on 2.0
    abi::Le<uint16_t> revision;
    abi::Le<uint16_t> vendor[2], product[2], product_revision[2];
    uint8_t  reserved[222];
};
static_assert(sizeof(VbeInfo) == 256);

struct [[gnu::packed]] VbeModeInfo {
    abi::Le<uint16_t> attributes;
    uint8_t  window_a, window_b;
    abi::Le<uint16_t> granularity, window_size; // KiB
    abi::Le<uint16_t> segment_a, segment_b;
    abi::Le<uint16_t> function[2]; // sets the window
    abi::Le<uint16_t> pitch;
    abi::Le<uint16_t> width, height; // pixels, or characters of text modes
    uint8_t  cell_width, cell_height, planes, bits, banks, model, bank_size, pages, one;
    struct [[gnu::packed]] Field { uint8_t bits, at; } red, green, blue, rest;
    uint8_t  direct;
    abi::Le<uint32_t> address; // of the linear memory
    uint8_t  reserved[212];
};
static_assert(sizeof(VbeModeInfo) == 256);

inline constexpr uint16_t kVbeSupported = 0x01, kVbeInfo = 0x02, kVbeText = 0x04, kVbeColor = 0x08, kVbeGraphics = 0x10, kVbeLinear = 0x80; // attributes
inline constexpr uint8_t kVbeWindow = 0x07; // exists, readable and writable
inline constexpr uint8_t kVbeModelText = 0, kVbeModelPlanes = 3, kVbeModelPacked = 4, kVbeModelDirect = 6;
inline constexpr uint16_t kVbeModeLinear = 0x4000, kVbeModeKeep = 0x8000, kVbeModeNumber = 0x01FF;
inline constexpr uint16_t kVbeOk = 0x004F, kVbeFailed = 0x014F, kVbeWrongMode = 0x034F;

} // namespace hw
