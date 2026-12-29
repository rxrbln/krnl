// Calendar arithmetic of the kernel, the HAL and the servers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace abi {

// Howard Hinnant's civil-from-days inverse: UTC (Y, M, D, hh, mm, ss) -> Unix epoch seconds.
inline uint64_t civil_to_unix(uint32_t y, uint32_t m, uint32_t d,
                              uint32_t hh, uint32_t mm, uint32_t ss) {
    if (y < 1970u || m < 1u || m > 12u || d < 1u || d > 31u) return 0u;
    const uint32_t yr = y - (m <= 2u), era = yr / 400u, yoe = yr - era * 400u;
    const uint32_t doy = (153u * (m + (m > 2u ? static_cast<uint32_t>(-3) : 9u)) + 2u) / 5u + d - 1u;
    const uint32_t doe = yoe * 365u + yoe / 4u - yoe / 100u + doy;
    const uint32_t days = era * 146097u + doe - 719468u;
    return static_cast<uint64_t>(days) * 86400ULL +
           static_cast<uint64_t>(hh) * 3600ULL +
           static_cast<uint64_t>(mm) * 60ULL +
           static_cast<uint64_t>(ss);
}

struct CivilTime {
    uint32_t year;
    uint8_t month, day, hour, min, sec;
    uint8_t weekday; // 0 = Sunday
};

inline constexpr uint64_t kUnixMax = 253402300799ULL; // the last second of the year 9999

// Civil from days, by the same author; secs up to kUnixMax.
inline CivilTime unix_to_civil(uint64_t secs) {
    const uint32_t days = static_cast<uint32_t>(secs / 86400u), tod = static_cast<uint32_t>(secs % 86400u);
    const uint32_t z = days + 719468u, era = z / 146097u, doe = z - era * 146097u;
    const uint32_t yoe = (doe - doe / 1460u + doe / 36524u - doe / 146096u) / 365u;
    const uint32_t doy = doe - (365u * yoe + yoe / 4u - yoe / 100u), mp = (5u * doy + 2u) / 153u;
    const uint32_t m = mp < 10u ? mp + 3u : mp - 9u;
    return {yoe + era * 400u + (m <= 2u), static_cast<uint8_t>(m), static_cast<uint8_t>(doy - (153u * mp + 2u) / 5u + 1u),
            static_cast<uint8_t>(tod / 3600u), static_cast<uint8_t>(tod % 3600u / 60u), static_cast<uint8_t>(tod % 60u),
            static_cast<uint8_t>((days + 4u) % 7u)};
}

inline uint8_t bcd_to_bin(uint8_t v) { return static_cast<uint8_t>((v & 0x0Fu) + (v >> 4) * 10u); }
inline uint8_t bin_to_bcd(uint8_t v) { return static_cast<uint8_t>(v / 10u << 4 | v % 10u); }

} // namespace abi
