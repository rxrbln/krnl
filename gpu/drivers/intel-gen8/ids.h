// Intel Gen8 to Gen11 platforms by PCI device ID: the IDs of the PRMs, then the ID ranges of each platform
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/intel-common/devid.h"

namespace fb::gen8 {

enum class Platform : uint8_t { kNone, kBdw, kChv, kSkl, kBxt, kKbl, kCfl, kGlk, kIcl, kEhl };

struct Id {
    Platform platform = Platform::kNone;
    bool listed = false; // in a PRM
};

namespace ids {
constexpr Id bdw{Platform::kBdw, true}, skl{Platform::kSkl, true}, kbl{Platform::kKbl, true}, bxt{Platform::kBxt, true};
constexpr Id cfl{Platform::kCfl, true}, icl{Platform::kIcl, true};
} // namespace ids

// Vol 4 Configurations of BDW, SKL, KBL, ICL; BXT vol 3; CFL, WHL, CML and AML datasheet volume 1. The ranges
// catch the rest of each family; the PRMs give no IDs for CHV, GLK, EHL and JSL.
inline constexpr intel::IdRange<Id> kIds[] = {
    {0x1606, 0x1606, ids::bdw}, {0x1612, 0x1612, ids::bdw}, {0x1616, 0x1616, ids::bdw}, {0x161e, 0x161e, ids::bdw},
    {0x1626, 0x1626, ids::bdw}, {0x162b, 0x162b, ids::bdw},
    {0x1902, 0x1902, ids::skl}, {0x1906, 0x1906, ids::skl}, {0x190b, 0x190b, ids::skl}, {0x1912, 0x1912, ids::skl},
    {0x1916, 0x1916, ids::skl}, {0x191b, 0x191b, ids::skl}, {0x191d, 0x191e, ids::skl}, {0x1923, 0x1923, ids::skl},
    {0x1926, 0x1927, ids::skl}, {0x192d, 0x192d, ids::skl}, {0x193b, 0x193b, ids::skl}, {0x193d, 0x193d, ids::skl},
    {0x5902, 0x5902, ids::kbl}, {0x5904, 0x5904, ids::kbl}, {0x5906, 0x5906, ids::kbl}, {0x590c, 0x590c, ids::kbl},
    {0x590f, 0x5910, ids::kbl}, {0x5912, 0x5912, ids::kbl}, {0x5916, 0x5916, ids::kbl}, {0x591a, 0x591f, ids::kbl},
    {0x5926, 0x5927, ids::kbl}, {0x87c0, 0x87c0, ids::kbl}, {0x87ca, 0x87ca, ids::cfl},
    {0x1a84, 0x1a85, ids::bxt}, {0x5a84, 0x5a85, ids::bxt},
    {0x3e90, 0x3e94, ids::cfl}, {0x3e96, 0x3e96, ids::cfl}, {0x3e98, 0x3e9c, ids::cfl}, {0x3ea0, 0x3ea1, ids::cfl},
    {0x3ea5, 0x3ea6, ids::cfl}, {0x3ea8, 0x3ea9, ids::cfl},
    {0x9b21, 0x9b21, ids::cfl}, {0x9b41, 0x9b41, ids::cfl}, {0x9ba4, 0x9ba4, ids::cfl}, {0x9ba8, 0x9ba8, ids::cfl},
    {0x9baa, 0x9baa, ids::cfl}, {0x9bac, 0x9bac, ids::cfl}, {0x9bc4, 0x9bc6, ids::cfl}, {0x9bc8, 0x9bc8, ids::cfl},
    {0x9bca, 0x9bca, ids::cfl}, {0x9bcc, 0x9bcc, ids::cfl}, {0x9be6, 0x9be6, ids::cfl}, {0x9bf6, 0x9bf6, ids::cfl},
    {0x8a51, 0x8a52, ids::icl}, {0x8a56, 0x8a56, ids::icl}, {0x8a58, 0x8a58, ids::icl}, {0x8a5a, 0x8a5a, ids::icl},
    {0x8a5c, 0x8a5c, ids::icl},
    // no public PRM ID list: Linux 7.3 include/drm/intel/pciids.h (CHV, GLK, EHL, JSL)
    {0x22b0, 0x22b3, {Platform::kChv}}, {0x3184, 0x3185, {Platform::kGlk}},
    {0x4541, 0x4541, {Platform::kEhl}}, {0x4551, 0x4551, {Platform::kEhl}}, {0x4555, 0x4555, {Platform::kEhl}},
    {0x4557, 0x4557, {Platform::kEhl}}, {0x4570, 0x4571, {Platform::kEhl}},
    {0x4e51, 0x4e51, {Platform::kEhl}}, {0x4e55, 0x4e55, {Platform::kEhl}}, {0x4e57, 0x4e57, {Platform::kEhl}}, // Jasper Lake
    {0x4e61, 0x4e61, {Platform::kEhl}}, {0x4e71, 0x4e71, {Platform::kEhl}},
    // ranges, not from the PRMs; Linux 7.3 pciids.h puts no ID of another platform inside them
    {0x1600, 0x16ff, {Platform::kBdw}}, {0x1900, 0x19ff, {Platform::kSkl}}, {0x5900, 0x59ff, {Platform::kKbl}},
    {0x3e00, 0x3eff, {Platform::kCfl}}, {0x9b00, 0x9bff, {Platform::kCfl}}, {0x8a00, 0x8aff, {Platform::kIcl}},
};

static_assert(intel::ids_ok(kIds));
inline constexpr Id id_for(uint16_t device) { return intel::match_id(kIds, device, Id{}); }

// SKL/KBL/CFL package segment, for the DDI buffer translations (SKL vol 12 p.181, KBL vol 12 p.187): U and Y have
// their own values, H and S the default
enum class Segment : uint8_t { kHs, kU, kY };

// U and Y IDs of SKL vol 4 p.12 (mobile 1906, 1916, 1923, 1926, 1927; 191E HD 515), KBL vol 4 p.10, CFL, WHL, CML
// and AML datasheet volume 1; the rest from Linux 7.3 intel_display_device.c:688-800 (subplatforms ULT, ULX)
inline constexpr intel::IdRange<Segment> kSegments[] = {
    {0x1906, 0x1906, Segment::kU}, {0x190e, 0x190e, Segment::kY}, {0x1913, 0x1913, Segment::kU}, {0x1915, 0x1915, Segment::kY},
    {0x1916, 0x1916, Segment::kU}, {0x191e, 0x191e, Segment::kY}, {0x1921, 0x1921, Segment::kU}, {0x1923, 0x1923, Segment::kU},
    {0x1926, 0x1927, Segment::kU}, {0x3ea0, 0x3ea9, Segment::kU}, {0x5906, 0x5906, Segment::kU}, {0x590e, 0x590e, Segment::kY},
    {0x5913, 0x5913, Segment::kU}, {0x5915, 0x5915, Segment::kY}, {0x5916, 0x5916, Segment::kU}, {0x591c, 0x591c, Segment::kY},
    {0x591e, 0x591e, Segment::kY}, {0x5921, 0x5921, Segment::kU}, {0x5926, 0x5926, Segment::kU}, {0x87c0, 0x87c0, Segment::kY},
    {0x87ca, 0x87ca, Segment::kY}, {0x9b21, 0x9b21, Segment::kU}, {0x9b41, 0x9b41, Segment::kU}, {0x9baa, 0x9baa, Segment::kU},
    {0x9bac, 0x9bac, Segment::kU}, {0x9bca, 0x9bca, Segment::kU}, {0x9bcc, 0x9bcc, Segment::kU},
};
static_assert(intel::ids_ok(kSegments));
inline constexpr Segment segment_for(uint16_t device) { return intel::match_id(kSegments, device, Segment::kHs); }

// Per platform, from the PRMs
struct PlatformInfo {
    const char* name;
    uint8_t verx10;     // 80, 90, 110
    bool llc;           // the CPU's last level cache is shared, otherwise engines snoop or bypass it
    bool elsq;          // execlist submission queue and control register instead of the submit port (ICL)
    uint32_t lrc_pages; // render context: PPHWSP and register state (vol 7 Context Layout: 20 pages)
    bool edp_linear = false; // KBL linear watermark rules on a firmware-scaled eDP pipe
};

// BDW, CHV, SKL, KBL give 20 pages; the same for the others, ICL grows it by CXT_SIZE
inline constexpr PlatformInfo kPlatforms[] = {
    {"none", 0, false, false, 0},  {"bdw", 80, true, false, 20},  {"chv", 80, false, false, 20},
    {"skl", 90, true, false, 20},  {"bxt", 90, false, false, 20}, {"kbl", 90, true, false, 20, true},
    {"cfl", 90, true, false, 20, true},  {"glk", 90, false, false, 20}, {"icl", 110, true, true, 20},
    {"ehl", 110, false, true, 20},
};
inline constexpr const PlatformInfo& platform_info(Platform p) { return kPlatforms[static_cast<size_t>(p)]; }

} // namespace fb::gen8
