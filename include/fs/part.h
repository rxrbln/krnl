// Shared partition table on-disk layout constants and probes (MBR, GPT, APM, Sun, SGI)
// Used by blk-srv, blkid, volume probing, and wipefs.
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "abi/endian.h"

namespace part {

// --- MBR (DOS) ---
inline constexpr size_t   kMbrDiskSigOff  = 440u;
inline constexpr size_t   kMbrTableOff    = 446u;
inline constexpr size_t   kMbrEntrySize   = 16u;
inline constexpr size_t   kMbrPartCount   = 4u;
inline constexpr size_t   kMbrSigOff      = 510u;
inline constexpr uint16_t kMbrSig         = 0xAA55u;

inline constexpr size_t   kMbrEntBootOff  = 0u;
inline constexpr size_t   kMbrEntTypeOff  = 4u;
inline constexpr size_t   kMbrEntLbaOff   = 8u;
inline constexpr size_t   kMbrEntCountOff = 12u;

inline constexpr uint8_t  kMbrTypeExt     = 0x05u;
inline constexpr uint8_t  kMbrTypeFat32   = 0x0Bu;
inline constexpr uint8_t  kMbrTypeFat32L  = 0x0Cu;
inline constexpr uint8_t  kMbrTypeExtLba  = 0x0Fu;
inline constexpr uint8_t  kMbrTypeLinux   = 0x83u;
inline constexpr uint8_t  kMbrTypeGpt     = 0xEEu;
inline constexpr uint8_t  kMbrTypeEfi     = 0xEFu;

// --- GPT (UEFI) ---
inline constexpr char     kGptMagic[8]    = {'E', 'F', 'I', ' ', 'P', 'A', 'R', 'T'};
inline constexpr size_t   kGptHeaderLba   = 1u;
inline constexpr size_t   kGptHeaderSize  = 92u;
inline constexpr size_t   kGptHeaderSizeOff = 12u;
inline constexpr size_t   kGptCrcOff      = 16u;
inline constexpr size_t   kGptMyLbaOff    = 24u;
inline constexpr size_t   kGptAltLbaOff   = 32u;
inline constexpr size_t   kGptFirstLbaOff = 40u;
inline constexpr size_t   kGptLastLbaOff  = 48u;
inline constexpr size_t   kGptDiskGuidOff = 56u;
inline constexpr size_t   kGptPartLbaOff  = 72u;
inline constexpr size_t   kGptEntriesOff  = 80u;
inline constexpr size_t   kGptEntSizeOff  = 84u;
inline constexpr size_t   kGptEntCrcOff   = 88u;

inline constexpr size_t   kGptEntTypeOff  = 0u;
inline constexpr size_t   kGptEntUuidOff  = 16u;
inline constexpr size_t   kGptEntFirstOff = 32u;
inline constexpr size_t   kGptEntLastOff  = 40u;

// --- Apple Partition Map (APM) ---
inline constexpr char     kApmDdmMagic[2] = {'E', 'R'};
inline constexpr char     kApmMapMagic[2] = {'P', 'M'};
inline constexpr size_t   kApmDdmBlkSzOff = 2u;
inline constexpr size_t   kApmMapCountOff = 4u;
inline constexpr size_t   kApmPStartOff   = 8u;
inline constexpr size_t   kApmPCountOff   = 12u;
inline constexpr size_t   kApmPTypeOff    = 48u;

// --- Sun & SGI disklabels ---
inline constexpr size_t   kSunMagicOff    = 508u;
inline constexpr uint16_t kSunMagic       = 0xDABEu; // big-endian
inline constexpr size_t   kSgiMagicOff    = 0u;
inline constexpr uint32_t kSgiMagic       = 0x0BE5A941u; // big-endian

inline bool has_mbr_sig(const uint8_t* sec0) {
    return sec0[kMbrSigOff] == 0x55u && sec0[kMbrSigOff + 1u] == 0xAAu;
}

inline bool is_protective_mbr(const uint8_t* sec0) {
    if (!has_mbr_sig(sec0)) return false;
    for (size_t i = 0; i < kMbrPartCount; ++i) {
        if (sec0[kMbrTableOff + i * kMbrEntrySize + kMbrEntTypeOff] == kMbrTypeGpt) return true;
    }
    return false;
}

inline bool has_gpt_header(const uint8_t* hdr) {
    return __builtin_memcmp(hdr, kGptMagic, sizeof(kGptMagic)) == 0;
}

inline bool has_valid_mbr_entries(const uint8_t* sec0) {
    if (!has_mbr_sig(sec0)) return false;
    bool any = false;
    for (size_t i = 0; i < kMbrPartCount; ++i) {
        const uint8_t* const e = sec0 + kMbrTableOff + i * kMbrEntrySize;
        const uint8_t boot = e[kMbrEntBootOff];
        const uint8_t type = e[kMbrEntTypeOff];
        if (boot != 0u && boot != 0x80u) return false;
        if (type != 0u && abi::rd_le32(e + kMbrEntLbaOff) != 0u && abi::rd_le32(e + kMbrEntCountOff) != 0u) {
            any = true;
        }
    }
    return any;
}

inline bool has_apm_map(const uint8_t* sec0, const uint8_t* sec1) {
    if (__builtin_memcmp(sec1, kApmMapMagic, 2u) != 0) return false;
    const uint32_t count = abi::rd_be32(sec1 + kApmMapCountOff);
    if (count == 0u || count > 256u) return false;
    if (__builtin_memcmp(sec0, kApmDdmMagic, 2u) == 0) return true;
    return __builtin_memcmp(sec1 + kApmPTypeOff, "Apple_", 6u) == 0;
}

inline bool has_sun_label(const uint8_t* sec0) {
    if (abi::rd_be16(sec0 + kSunMagicOff) != kSunMagic) return false;
    uint16_t xsum = 0;
    for (size_t i = 0; i < 512u; i += 2u) xsum ^= abi::rd_be16(sec0 + i);
    return xsum == 0u;
}

inline bool has_sgi_label(const uint8_t* sec0) {
    if (abi::rd_be32(sec0 + kSgiMagicOff) != kSgiMagic) return false;
    uint32_t sum = 0;
    for (size_t i = 0; i < 512u; i += 4u) sum += abi::rd_be32(sec0 + i);
    return sum == 0u;
}

} // namespace part
