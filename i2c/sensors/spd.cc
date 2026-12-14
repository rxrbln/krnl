// SPD decoding (JEDEC 21-C): DDR3, DDR4 and DDR5 type, capacity, data rate and part number
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "sensors/sensors.h"

#include "abi/syscall.h"

namespace i2c {
namespace {

uint16_t crc16(const uint8_t* p, size_t n) {
    uint32_t crc = 0;
    for (size_t i = 0; i < n; ++i) {
        crc ^= static_cast<uint32_t>(p[i]) << 8;
        for (int b = 0; b < 8; ++b) crc = (crc & 0x8000u) ? (crc << 1) ^ 0x1021u : crc << 1;
    }
    return static_cast<uint16_t>(crc);
}

bool crc_at(const uint8_t* s, size_t covered, size_t at) {
    return crc16(s, covered) == static_cast<uint16_t>(s[at] | (s[at + 1] << 8));
}

void set_str(char* dst, size_t cap, const char* src) {
    size_t i = 0;
    for (; src[i] && i + 1 < cap; ++i) dst[i] = src[i];
    dst[i] = '\0';
}

// Printable part number with trailing padding removed.
void set_part(Dimm& d, const uint8_t* p, size_t n) {
    size_t k = 0;
    for (size_t i = 0; i < n && k + 1 < sizeof(d.part); ++i) d.part[k++] = (p[i] >= 0x20 && p[i] < 0x7F) ? static_cast<char>(p[i]) : '.';
    while (k > 0 && (d.part[k - 1] == ' ' || d.part[k - 1] == '.')) --k;
    d.part[k] = '\0';
}

const char* module_ddr34(uint8_t t) {
    switch (t & 0x0F) {
    case 0x01: return "RDIMM";
    case 0x02: return "UDIMM";
    case 0x03: return "SO-DIMM";
    case 0x04: return "LRDIMM";  // DDR3: Micro-DIMM
    case 0x05: return "Mini-RDIMM";
    case 0x06: return "Mini-UDIMM";
    case 0x08: return "SO-RDIMM";
    case 0x09: return "SO-UDIMM";
    default:   return "module";
    }
}

int32_t ftb_ps(int8_t v, uint8_t timebase) {
    const uint32_t div = timebase & 0x0F;
    return div ? static_cast<int32_t>(v) * static_cast<int32_t>(timebase >> 4) / static_cast<int32_t>(div) : 0;
}

// JEDEC speed grades are multiples of 400/3 MT/s (DDR3-1333, DDR4-2400, DDR5-5600); snap within 1%.
uint32_t mts_from_tck(int32_t tck_ps) {
    if (tck_ps <= 0) return 0;
    const uint32_t tck = static_cast<uint32_t>(tck_ps);
    const uint32_t raw = (2000000u + tck / 2u) / tck;
    const uint32_t grade = ((raw * 3u + 200u) / 400u) * 400u / 3u;
    const uint32_t diff = grade > raw ? grade - raw : raw - grade;
    return diff * 100u <= raw ? grade : raw;
}

bool ddr3(const uint8_t* s, size_t len, Dimm& d) {
    if (len < 128) return false;
    const uint32_t cap_mbit = 256u << (s[4] & 0x0F);
    const uint32_t width = 4u << (s[7] & 0x07), ranks = ((s[7] >> 3) & 0x07) + 1u;
    const uint32_t bus = 8u << (s[8] & 0x07);
    if ((s[4] & 0x0F) > 6 || (s[7] & 0x07) > 3 || (s[8] & 0x07) > 3) return false;
    d.size_mib = cap_mbit / 8u * (bus / width) * ranks;
    d.ecc = ((s[8] >> 3) & 0x03) == 1;
    if (s[10] && s[11]) {
        const uint32_t mtb_fs = 1000000u * s[10] / s[11];
        const auto tck_ps = static_cast<int32_t>(abi::divmod_u64_u32(static_cast<uint64_t>(s[12]) * mtb_fs, 1000u));
        d.mts = mts_from_tck(tck_ps + ftb_ps(static_cast<int8_t>(s[34]), s[9]));
    }
    set_str(d.module, sizeof(d.module), (s[3] & 0x0F) == 0x04 ? "Micro-DIMM" : module_ddr34(s[3]));
    d.crc_ok = crc_at(s, (s[0] & 0x80) ? 117 : 126, 126);
    d.jedec_mfr = static_cast<uint16_t>(((s[117] & 0x7F) << 8) | s[118]);
    if (len >= 146) set_part(d, s + 128, 18);
    return true;
}

bool ddr4(const uint8_t* s, size_t len, Dimm& d) {
    if (len < 128) return false;
    static constexpr uint32_t kDensity[] = {256, 512, 1024, 2048, 4096, 8192, 16384, 32768, 12288, 24576};
    const uint32_t dens = s[4] & 0x0F;
    if (dens >= sizeof(kDensity) / sizeof(kDensity[0]) || (s[12] & 0x07) > 3 || (s[13] & 0x07) > 3) return false;
    const uint32_t width = 4u << (s[12] & 0x07), ranks = ((s[12] >> 3) & 0x07) + 1u;
    const uint32_t bus = 8u << (s[13] & 0x07);
    // 3DS stacks multiply the logical ranks by the die count.
    const uint32_t dies = ((s[6] & 0x03) == 0x02) ? ((s[6] >> 4) & 0x07) + 1u : 1u;
    d.size_mib = kDensity[dens] / 8u * (bus / width) * ranks * dies;
    d.ecc = ((s[13] >> 3) & 0x03) == 1;
    if ((s[17] & 0x0F) == 0) d.mts = mts_from_tck(s[18] * 125 + static_cast<int8_t>(s[125]));
    set_str(d.module, sizeof(d.module), module_ddr34(s[3]));
    d.crc_ok = crc_at(s, 126, 126);
    if (len >= 349) {
        d.jedec_mfr = static_cast<uint16_t>(((s[320] & 0x7F) << 8) | s[321]);
        set_part(d, s + 329, 20);
    }
    return true;
}

bool ddr5(const uint8_t* s, size_t len, Dimm& d) {
    if (len < 256) return false;
    static constexpr uint32_t kDensityGbit[] = {0, 4, 8, 12, 16, 24, 32, 48, 64};
    static constexpr uint32_t kDies[] = {1, 0, 2, 4, 8, 16};
    const uint32_t dens = s[4] & 0x1F, die_code = (s[4] >> 5) & 0x07;
    if (!dens || dens >= 9 || die_code >= 6 || !kDies[die_code] || ((s[6] >> 5) & 0x07) > 3 ||
        (s[235] & 0x07) > 3) {
        return false;
    }
    const uint32_t width = 4u << ((s[6] >> 5) & 0x07);
    const uint32_t ranks = ((s[234] >> 3) & 0x07) + 1u;
    const uint32_t bus = 8u << (s[235] & 0x07);
    const uint32_t channels = ((s[235] >> 5) & 0x03) + 1u;
    d.size_mib = channels * (bus / width) * kDies[die_code] * kDensityGbit[dens] * 128u * ranks;
    d.ecc = ((s[235] >> 3) & 0x03) != 0;
    d.mts = mts_from_tck(s[20] | (s[21] << 8));
    static constexpr const char* kTypes[] = {"module", "RDIMM", "UDIMM", "SO-DIMM", "LRDIMM", "module", "module",
                                             "MRDIMM", "module", "module", "DDIMM", "Solder"};
    set_str(d.module, sizeof(d.module), kTypes[(s[3] & 0x0F) < 12 ? (s[3] & 0x0F) : 0]);
    d.crc_ok = len >= 512 && crc_at(s, 510, 510);
    if (len >= 551) {
        d.jedec_mfr = static_cast<uint16_t>(((s[512] & 0x7F) << 8) | s[513]);
        set_part(d, s + 521, 30);
    }
    return true;
}

} // namespace

bool spd_decode(const uint8_t* s, size_t len, Dimm& d) {
    if (len < 128) return false;
    d.type = s[2];
    switch (s[2]) {
    case 0x0B: return ddr3(s, len, d);
    case 0x0C:
    case 0x0E: return ddr4(s, len, d);
    case 0x12: return ddr5(s, len, d);
    default:   return false;
    }
}

} // namespace i2c
