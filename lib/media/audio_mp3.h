// Native zero-dependency MPEG-1 / MPEG-2 / MPEG-2.5 Layer III (MP3) Audio Decoder
// Implements ISO/IEC 11172-3 & ISO/IEC 13818-3 Layer III:
//   - Bit reservoir (main_data_begin), MPEG-1 & MPEG-2/2.5 side info & scalefactors
//   - All 32 ISO Huffman pair tables + quad tables A/B + linbits escape
//   - Requantization, M/S & Intensity stereo, short-block reorder, alias reduction
//   - 12/36-point IMDCT with long/start/short/stop/mixed windows & overlap-add
//   - 32-band polyphase synthesis filterbank (512-tap ISO Table B.3 window) -> float32 PCM
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace media {

namespace mp3_detail {

constexpr double kPi = 3.14159265358979323846;

// Bitrates in kbps: [mpeg2_or_25][bitrate_index]
inline constexpr uint16_t kBitrates[2][16] = {
    {0, 32, 40, 48, 56, 64, 80, 96, 112, 128, 160, 192, 224, 256, 320, 0}, // MPEG-1 Layer III
    {0,  8, 16, 24, 32, 40, 48, 56,  64,  80,  96, 112, 128, 144, 160, 0}, // MPEG-2 / 2.5 Layer III
};

// Sample rates in Hz: [ver_idx: 0=MPEG1, 1=MPEG2, 2=MPEG2.5][sr_idx]
inline constexpr uint32_t kSampleRates[3][4] = {
    {44100, 48000, 32000, 0},
    {22050, 24000, 16000, 0},
    {11025, 12000,  8000, 0},
};

// Scalefactor band widths (long blocks: 22 bands; index = ver_idx*3 + sr_idx)
inline constexpr uint8_t kSfbLongWidth[9][22] = {
    {4,4,4,4,4,4,6,6,8,8,10,12,16,20,24,28,34,42,50,54,76,158},          // 44100
    {4,4,4,4,4,4,6,6,6,8,10,12,16,18,22,28,34,40,46,54,54,192},          // 48000
    {4,4,4,4,4,4,6,6,8,10,12,16,20,24,30,38,46,56,68,84,102,26},         // 32000
    {6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54},        // 22050
    {6,6,6,6,6,6,8,10,12,14,16,18,22,26,32,38,46,54,62,70,76,36},        // 24000
    {6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54},        // 16000
    {6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54},        // 11025
    {6,6,6,6,6,6,8,10,12,14,16,20,24,28,32,38,46,52,60,68,58,54},        // 12000
    {12,12,12,12,12,12,16,20,24,28,32,40,48,56,64,76,90,2,2,2,2,2},      // 8000
};

// Scalefactor band widths (short blocks: 13 bands per window)
inline constexpr uint8_t kSfbShortWidth[9][13] = {
    {4,4,4,4,6,8,10,12,14,18,22,30,56},   // 44100
    {4,4,4,4,6,6,10,12,14,16,20,26,66},   // 48000
    {4,4,4,4,6,8,12,16,20,26,34,42,12},   // 32000
    {4,4,4,6,6,8,10,14,18,26,32,42,18},  // 22050
    {4,4,4,6,8,10,12,14,18,24,32,44,12},  // 24000
    {4,4,4,6,8,10,12,14,18,24,30,40,18},  // 16000
    {4,4,4,6,8,10,12,14,18,24,30,40,18},  // 11025
    {4,4,4,6,8,10,12,14,18,24,30,40,18},  // 12000
    {8,8,8,12,16,20,24,28,36,2,2,2,26},   // 8000
};

inline constexpr uint8_t kPretab[22] = {
    0,0,0,0,0,0,0,0,0,0,0, 1,1,1,1,2,2,3,3,3,2,0
};

inline constexpr uint8_t kSlen1[16] = {0,0,0,0,3,1,1,1,2,2,2,3,3,3,4,4};
inline constexpr uint8_t kSlen2[16] = {0,1,2,3,0,1,2,3,1,2,3,1,2,3,2,3};

// ISO/IEC 13818-3 MPEG-2 scalefactor partition counts [part_idx][block_type_cat][4]
inline constexpr uint8_t kMpeg2SfbParts[6][3][4] = {
    {{6,5,5,5}, {9,9,9,9},   {6,9,9,9}},
    {{6,5,7,3}, {9,9,12,6},  {6,9,12,6}},
    {{11,10,0,0},{18,18,0,0},{15,18,0,0}},
    {{7,7,7,0}, {12,12,12,0},{6,15,12,0}},
    {{6,6,6,3}, {12,9,9,6},  {6,12,9,6}},
    {{8,8,5,0}, {15,12,9,0}, {6,18,9,0}},
};

struct FrameHeader {
    uint8_t  version = 0;       // 0=MPEG1, 1=MPEG2, 2=MPEG2.5
    uint8_t  sr_idx = 0;        // 0..2
    uint32_t sample_rate = 0;
    uint32_t bitrate_kbps = 0;
    uint8_t  channels = 0;
    uint8_t  mode = 0;          // 0=stereo, 1=joint, 2=dual, 3=mono
    uint8_t  mode_ext = 0;      // bit0=intensity, bit1=ms
    bool     has_crc = false;
    bool     padding = false;
    uint32_t frame_bytes = 0;
    uint32_t samples_per_frame = 0;
    uint8_t  granules = 0;
    uint8_t  sfb_table_idx = 0;
};

inline bool parse_header(const uint8_t* h, FrameHeader& out) {
    if (h[0] != 0xFF || (h[1] & 0xE0u) != 0xE0u) return false;
    const uint8_t ver_bits = (h[1] >> 3) & 3u;
    const uint8_t layer_bits = (h[1] >> 1) & 3u;
    if (ver_bits == 1u || layer_bits != 1u) return false; // Layer III only
    const uint8_t br_idx = (h[2] >> 4) & 0x0Fu;
    const uint8_t sr_idx = (h[2] >> 2) & 0x03u;
    if (br_idx == 0u || br_idx == 15u || sr_idx == 3u) return false;

    const uint8_t ver = (ver_bits == 3u) ? 0u : ((ver_bits == 2u) ? 1u : 2u);
    const uint32_t sr = kSampleRates[ver][sr_idx];
    const uint32_t br = kBitrates[ver != 0u ? 1 : 0][br_idx];
    if (sr == 0 || br == 0) return false;

    out.version = ver;
    out.sr_idx = sr_idx;
    out.sample_rate = sr;
    out.bitrate_kbps = br;
    out.has_crc = (h[1] & 1u) == 0u;
    out.padding = ((h[2] >> 1) & 1u) != 0u;
    out.mode = (h[3] >> 6) & 3u;
    out.mode_ext = (h[3] >> 4) & 3u;
    out.channels = (out.mode == 3u) ? 1u : 2u;
    out.granules = (ver == 0u) ? 2u : 1u;
    out.samples_per_frame = (ver == 0u) ? 1152u : 576u;
    out.frame_bytes = ((ver == 0u ? 144000u : 72000u) * br) / sr + (out.padding ? 1u : 0u);
    out.sfb_table_idx = static_cast<uint8_t>(ver * 3u + sr_idx);
    return out.frame_bytes >= 24u;
}

inline bool is_vbr_tag_frame(const uint8_t* frame, const FrameHeader& hdr) {
    const size_t si_off = 4u + (hdr.has_crc ? 2u : 0u);
    const size_t si_bytes = (hdr.version == 0u)
        ? (hdr.channels == 1u ? 17u : 32u)
        : (hdr.channels == 1u ? 9u : 17u);
    if (si_off + si_bytes + 4u <= hdr.frame_bytes) {
        const uint8_t* tag = frame + si_off + si_bytes;
        if (std::memcmp(tag, "Xing", 4) == 0 || std::memcmp(tag, "Info", 4) == 0) return true;
    }
    if (hdr.frame_bytes >= 40u && std::memcmp(frame + 36, "VBRI", 4) == 0) return true;
    return false;
}

// ============================================================================
// ISO/IEC 11172-3 Table B.7 Huffman Tables
// ============================================================================
inline constexpr uint8_t kHuffDim[32] = {
    0, 2, 3, 3, 0, 4, 4, 6, 6, 6, 8, 8, 8, 16, 0, 16,
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16
};
inline constexpr uint8_t kHuffLinbits[32] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
    1, 2, 3, 4, 6, 8, 10, 13, 4, 5, 6, 7, 8, 9, 11, 13
};

struct HuffEntry { uint8_t len; uint16_t code; };

inline constexpr HuffEntry kHuff1[4] = {
    {1,0x1},{3,0x1},
    {2,0x1},{3,0x0},
};
inline constexpr HuffEntry kHuff2[9] = {
    {1,0x1},{3,0x2},{6,0x1},
    {3,0x3},{3,0x1},{5,0x1},
    {5,0x3},{5,0x2},{6,0x0},
};
inline constexpr HuffEntry kHuff3[9] = {
    {2,0x3},{2,0x2},{6,0x1},
    {3,0x1},{2,0x1},{5,0x1},
    {5,0x3},{5,0x2},{6,0x0},
};
inline constexpr HuffEntry kHuff5[16] = {
    {1,0x1},{3,0x2},{6,0x6},{7,0x5},
    {3,0x3},{3,0x1},{6,0x4},{7,0x4},
    {6,0x7},{6,0x5},{7,0x7},{8,0x1},
    {7,0x6},{6,0x1},{7,0x1},{8,0x0},
};
inline constexpr HuffEntry kHuff6[16] = {
    {3,0x7},{3,0x3},{5,0x5},{7,0x1},
    {3,0x6},{2,0x2},{4,0x3},{5,0x2},
    {4,0x5},{4,0x4},{5,0x4},{6,0x1},
    {6,0x3},{5,0x3},{6,0x2},{7,0x0},
};
inline constexpr HuffEntry kHuff7[36] = {
    {1,0x1},{3,0x2},{6,0xa},{8,0x13},{8,0x10},{9,0xa},
    {3,0x3},{4,0x3},{6,0x7},{7,0xa},{7,0x5},{8,0x3},
    {6,0xb},{5,0x4},{7,0xd},{8,0x11},{8,0x8},{9,0x4},
    {7,0xc},{7,0xb},{8,0x12},{9,0xf},{9,0xb},{9,0x2},
    {7,0x7},{7,0x6},{8,0x9},{9,0xe},{9,0x3},{10,0x1},
    {8,0x6},{8,0x4},{9,0x5},{10,0x3},{10,0x2},{10,0x0},
};
inline constexpr HuffEntry kHuff8[36] = {
    {2,0x3},{3,0x4},{6,0x6},{8,0x12},{8,0xc},{9,0x5},
    {3,0x5},{2,0x1},{4,0x2},{8,0x10},{8,0x9},{8,0x3},
    {6,0x7},{4,0x3},{6,0x5},{8,0xe},{8,0x7},{9,0x3},
    {8,0x13},{8,0x11},{8,0xf},{9,0xd},{9,0xa},{10,0x4},
    {8,0xd},{7,0x5},{8,0x8},{9,0xb},{10,0x5},{10,0x1},
    {9,0xc},{8,0x4},{9,0x4},{9,0x1},{11,0x1},{11,0x0},
};
inline constexpr HuffEntry kHuff9[36] = {
    {3,0x7},{3,0x5},{5,0x9},{6,0xe},{8,0xf},{9,0x7},
    {3,0x6},{3,0x4},{4,0x5},{5,0x5},{6,0x6},{8,0x7},
    {4,0x7},{4,0x6},{5,0x8},{6,0x8},{7,0x8},{8,0x5},
    {6,0xf},{5,0x6},{6,0x9},{7,0xa},{7,0x5},{8,0x1},
    {7,0xb},{6,0x7},{7,0x9},{7,0x6},{8,0x4},{9,0x1},
    {8,0xe},{7,0x4},{8,0x6},{8,0x2},{9,0x6},{9,0x0},
};
inline constexpr HuffEntry kHuff10[64] = {
    {1,0x1},{3,0x2},{6,0xa},{8,0x17},{9,0x23},{9,0x1e},{9,0xc},{10,0x11},
    {3,0x3},{4,0x3},{6,0x8},{7,0xc},{8,0x12},{9,0x15},{8,0xc},{8,0x7},
    {6,0xb},{6,0x9},{7,0xf},{8,0x15},{9,0x20},{10,0x28},{9,0x13},{9,0x6},
    {7,0xe},{7,0xd},{8,0x16},{9,0x22},{10,0x2e},{10,0x17},{9,0x12},{10,0x7},
    {8,0x14},{8,0x13},{9,0x21},{10,0x2f},{10,0x1b},{10,0x16},{10,0x9},{10,0x3},
    {9,0x1f},{9,0x16},{10,0x29},{10,0x1a},{11,0x15},{11,0x14},{10,0x5},{11,0x3},
    {8,0xe},{8,0xd},{9,0xa},{10,0xb},{10,0x10},{10,0x6},{11,0x5},{11,0x1},
    {9,0x9},{8,0x8},{9,0x7},{10,0x8},{10,0x4},{11,0x4},{11,0x2},{11,0x0},
};
inline constexpr HuffEntry kHuff11[64] = {
    {2,0x3},{3,0x4},{5,0xa},{7,0x18},{8,0x22},{9,0x21},{8,0x15},{9,0xf},
    {3,0x5},{3,0x3},{4,0x4},{6,0xa},{8,0x20},{8,0x11},{7,0xb},{8,0xa},
    {5,0xb},{5,0x7},{6,0xd},{7,0x12},{8,0x1e},{9,0x1f},{8,0x14},{8,0x5},
    {7,0x19},{6,0xb},{7,0x13},{9,0x3b},{8,0x1b},{10,0x12},{8,0xc},{9,0x5},
    {8,0x23},{8,0x21},{8,0x1f},{9,0x3a},{9,0x1e},{10,0x10},{9,0x7},{10,0x5},
    {8,0x1c},{8,0x1a},{9,0x20},{10,0x13},{10,0x11},{11,0xf},{10,0x8},{11,0xe},
    {8,0xe},{7,0xc},{7,0x9},{8,0xd},{9,0xe},{10,0x9},{10,0x4},{10,0x1},
    {8,0xb},{7,0x4},{8,0x6},{9,0x6},{10,0x6},{10,0x3},{10,0x2},{10,0x0},
};
inline constexpr HuffEntry kHuff12[64] = {
    {4,0x9},{3,0x6},{5,0x10},{7,0x21},{8,0x29},{9,0x27},{9,0x26},{9,0x1a},
    {3,0x7},{3,0x5},{4,0x6},{5,0x9},{7,0x17},{7,0x10},{8,0x1a},{8,0xb},
    {5,0x11},{4,0x7},{5,0xb},{6,0xe},{7,0x15},{8,0x1e},{7,0xa},{8,0x7},
    {6,0x11},{5,0xa},{6,0xf},{6,0xc},{7,0x12},{8,0x1c},{8,0xe},{8,0x5},
    {7,0x20},{6,0xd},{7,0x16},{7,0x13},{8,0x12},{8,0x10},{8,0x9},{9,0x5},
    {8,0x28},{7,0x11},{8,0x1f},{8,0x1d},{8,0x11},{9,0xd},{8,0x4},{9,0x2},
    {8,0x1b},{7,0xc},{7,0xb},{8,0xf},{8,0xa},{9,0x7},{9,0x4},{10,0x1},
    {9,0x1b},{8,0xc},{8,0x8},{9,0xc},{9,0x6},{9,0x3},{9,0x1},{10,0x0},
};
inline constexpr HuffEntry kHuff13[256] = {
    {1,0x1},{4,0x5},{6,0xe},{7,0x15},{8,0x22},{9,0x33},{9,0x2e},{10,0x47},{9,0x2a},{10,0x34},{11,0x44},{11,0x34},{12,0x43},{12,0x2c},{13,0x2b},{13,0x13},
    {3,0x3},{4,0x4},{6,0xc},{7,0x13},{8,0x1f},{8,0x1a},{9,0x2c},{9,0x21},{9,0x1f},{9,0x18},{10,0x20},{10,0x18},{11,0x1f},{12,0x23},{12,0x16},{12,0xe},
    {6,0xf},{6,0xd},{7,0x17},{8,0x24},{9,0x3b},{9,0x31},{10,0x4d},{10,0x41},{9,0x1d},{10,0x28},{10,0x1e},{11,0x28},{11,0x1b},{12,0x21},{13,0x2a},{13,0x10},
    {7,0x16},{7,0x14},{8,0x25},{9,0x3d},{9,0x38},{10,0x4f},{10,0x49},{10,0x40},{10,0x2b},{11,0x4c},{11,0x38},{11,0x25},{11,0x1a},{12,0x1f},{13,0x19},{13,0xe},
    {8,0x23},{7,0x10},{9,0x3c},{9,0x39},{10,0x61},{10,0x4b},{11,0x72},{11,0x5b},{10,0x36},{11,0x49},{11,0x37},{12,0x29},{12,0x30},{13,0x35},{13,0x17},{14,0x18},
    {9,0x3a},{8,0x1b},{9,0x32},{10,0x60},{10,0x4c},{10,0x46},{11,0x5d},{11,0x54},{11,0x4d},{11,0x3a},{12,0x4f},{11,0x1d},{13,0x4a},{13,0x31},{14,0x29},{14,0x11},
    {9,0x2f},{9,0x2d},{10,0x4e},{10,0x4a},{11,0x73},{11,0x5e},{11,0x5a},{11,0x4f},{11,0x45},{12,0x53},{12,0x47},{12,0x32},{13,0x3b},{13,0x26},{14,0x24},{14,0xf},
    {10,0x48},{9,0x22},{10,0x38},{11,0x5f},{11,0x5c},{11,0x55},{12,0x5b},{12,0x5a},{12,0x56},{12,0x49},{13,0x4d},{13,0x41},{13,0x33},{14,0x2c},{16,0x2b},{16,0x2a},
    {9,0x2b},{8,0x14},{9,0x1e},{10,0x2c},{10,0x37},{11,0x4e},{11,0x48},{12,0x57},{12,0x4e},{12,0x3d},{12,0x2e},{13,0x36},{13,0x25},{14,0x1e},{15,0x14},{15,0x10},
    {10,0x35},{9,0x19},{10,0x29},{10,0x25},{11,0x2c},{11,0x3b},{11,0x36},{13,0x51},{12,0x42},{13,0x4c},{13,0x39},{14,0x36},{14,0x25},{14,0x12},{16,0x27},{15,0xb},
    {10,0x23},{10,0x21},{10,0x1f},{11,0x39},{11,0x2a},{12,0x52},{12,0x48},{13,0x50},{12,0x2f},{13,0x3a},{14,0x37},{13,0x15},{14,0x16},{15,0x1a},{16,0x26},{17,0x16},
    {11,0x35},{10,0x19},{10,0x17},{11,0x26},{12,0x46},{12,0x3c},{12,0x33},{12,0x24},{13,0x37},{13,0x1a},{13,0x22},{14,0x17},{15,0x1b},{15,0xe},{15,0x9},{16,0x7},
    {11,0x22},{11,0x20},{11,0x1c},{12,0x27},{12,0x31},{13,0x4b},{12,0x1e},{13,0x34},{14,0x30},{14,0x28},{15,0x34},{15,0x1c},{15,0x12},{16,0x11},{16,0x9},{16,0x5},
    {12,0x2d},{11,0x15},{12,0x22},{13,0x40},{13,0x38},{13,0x32},{14,0x31},{14,0x2d},{14,0x1f},{14,0x13},{14,0xc},{15,0xf},{16,0xa},{15,0x7},{16,0x6},{16,0x3},
    {13,0x30},{12,0x17},{12,0x14},{13,0x27},{13,0x24},{13,0x23},{15,0x35},{14,0x15},{14,0x10},{17,0x17},{15,0xd},{15,0xa},{15,0x6},{17,0x1},{16,0x4},{16,0x2},
    {12,0x10},{12,0xf},{13,0x11},{14,0x1b},{14,0x19},{14,0x14},{15,0x1d},{14,0xb},{15,0x11},{15,0xc},{16,0x10},{16,0x8},{19,0x1},{18,0x1},{19,0x0},{16,0x1},
};
inline constexpr HuffEntry kHuff15[256] = {
    {3,0x7},{4,0xc},{5,0x12},{7,0x35},{7,0x2f},{8,0x4c},{9,0x7c},{9,0x6c},{9,0x59},{10,0x7b},{10,0x6c},{11,0x77},{11,0x6b},{11,0x51},{12,0x7a},{13,0x3f},
    {4,0xd},{3,0x5},{5,0x10},{6,0x1b},{7,0x2e},{7,0x24},{8,0x3d},{8,0x33},{8,0x2a},{9,0x46},{9,0x34},{10,0x53},{10,0x41},{10,0x29},{11,0x3b},{11,0x24},
    {5,0x13},{5,0x11},{5,0xf},{6,0x18},{7,0x29},{7,0x22},{8,0x3b},{8,0x30},{8,0x28},{9,0x40},{9,0x32},{10,0x4e},{10,0x3e},{11,0x50},{11,0x38},{11,0x21},
    {6,0x1d},{6,0x1c},{6,0x19},{7,0x2b},{7,0x27},{8,0x3f},{8,0x37},{9,0x5d},{9,0x4c},{9,0x3b},{10,0x5d},{10,0x48},{10,0x36},{11,0x4b},{11,0x32},{11,0x1d},
    {7,0x34},{6,0x16},{7,0x2a},{7,0x28},{8,0x43},{8,0x39},{9,0x5f},{9,0x4f},{9,0x48},{9,0x39},{10,0x59},{10,0x45},{10,0x31},{11,0x42},{11,0x2e},{11,0x1b},
    {8,0x4d},{7,0x25},{7,0x23},{8,0x42},{8,0x3a},{8,0x34},{9,0x5b},{9,0x4a},{9,0x3e},{9,0x30},{10,0x4f},{10,0x3f},{11,0x5a},{11,0x3e},{11,0x28},{12,0x26},
    {9,0x7d},{7,0x20},{8,0x3c},{8,0x38},{8,0x32},{9,0x5c},{9,0x4e},{9,0x41},{9,0x37},{10,0x57},{10,0x47},{10,0x33},{11,0x49},{11,0x33},{12,0x46},{12,0x1e},
    {9,0x6d},{8,0x35},{8,0x31},{9,0x5e},{9,0x58},{9,0x4b},{9,0x42},{10,0x7a},{10,0x5b},{10,0x49},{10,0x38},{10,0x2a},{11,0x40},{11,0x2c},{11,0x15},{12,0x19},
    {9,0x5a},{8,0x2b},{8,0x29},{9,0x4d},{9,0x49},{9,0x3f},{9,0x38},{10,0x5c},{10,0x4d},{10,0x42},{10,0x2f},{11,0x43},{11,0x30},{12,0x35},{12,0x24},{12,0x14},
    {9,0x47},{8,0x22},{9,0x43},{9,0x3c},{9,0x3a},{9,0x31},{10,0x58},{10,0x4c},{10,0x43},{11,0x6a},{11,0x47},{11,0x36},{11,0x26},{12,0x27},{12,0x17},{12,0xf},
    {10,0x6d},{9,0x35},{9,0x33},{9,0x2f},{10,0x5a},{10,0x52},{10,0x3a},{10,0x39},{10,0x30},{11,0x48},{11,0x39},{11,0x29},{11,0x17},{12,0x1b},{13,0x3e},{12,0x9},
    {10,0x56},{9,0x2a},{9,0x28},{9,0x25},{10,0x46},{10,0x40},{10,0x34},{10,0x2b},{11,0x46},{11,0x37},{11,0x2a},{11,0x19},{12,0x1d},{12,0x12},{12,0xb},{13,0xb},
    {11,0x76},{10,0x44},{9,0x1e},{10,0x37},{10,0x32},{10,0x2e},{11,0x4a},{11,0x41},{11,0x31},{11,0x27},{11,0x18},{11,0x10},{12,0x16},{12,0xd},{13,0xe},{13,0x7},
    {11,0x5b},{10,0x2c},{10,0x27},{10,0x26},{10,0x22},{11,0x3f},{11,0x34},{11,0x2d},{11,0x1f},{12,0x34},{12,0x1c},{12,0x13},{12,0xe},{12,0x8},{13,0x9},{13,0x3},
    {12,0x7b},{11,0x3c},{11,0x3a},{11,0x35},{11,0x2f},{11,0x2b},{11,0x20},{11,0x16},{12,0x25},{12,0x18},{12,0x11},{12,0xc},{13,0xf},{13,0xa},{12,0x2},{13,0x1},
    {12,0x47},{11,0x25},{11,0x22},{11,0x1e},{11,0x1c},{11,0x14},{11,0x11},{12,0x1a},{12,0x15},{12,0x10},{12,0xa},{12,0x6},{13,0x8},{13,0x6},{13,0x2},{13,0x0},
};
inline constexpr HuffEntry kHuff16[256] = {
    {1,0x1},{4,0x5},{6,0xe},{8,0x2c},{9,0x4a},{9,0x3f},{10,0x6e},{10,0x5d},{11,0xac},{11,0x95},{11,0x8a},{12,0xf2},{12,0xe1},{12,0xc3},{13,0x178},{9,0x11},
    {3,0x3},{4,0x4},{6,0xc},{7,0x14},{8,0x23},{9,0x3e},{9,0x35},{9,0x2f},{10,0x53},{10,0x4b},{10,0x44},{11,0x77},{12,0xc9},{11,0x6b},{12,0xcf},{8,0x9},
    {6,0xf},{6,0xd},{7,0x17},{8,0x26},{9,0x43},{9,0x3a},{10,0x67},{10,0x5a},{11,0xa1},{10,0x48},{11,0x7f},{11,0x75},{11,0x6e},{12,0xd1},{12,0xce},{9,0x10},
    {8,0x2d},{7,0x15},{8,0x27},{9,0x45},{9,0x40},{10,0x72},{10,0x63},{10,0x57},{11,0x9e},{11,0x8c},{12,0xfc},{12,0xd4},{12,0xc7},{13,0x183},{13,0x16d},{10,0x1a},
    {9,0x4b},{8,0x24},{9,0x44},{9,0x41},{10,0x73},{10,0x65},{11,0xb3},{11,0xa4},{11,0x9b},{12,0x108},{12,0xf6},{12,0xe2},{13,0x18b},{13,0x17e},{13,0x16a},{9,0x9},
    {9,0x42},{8,0x1e},{9,0x3b},{9,0x38},{10,0x66},{11,0xb9},{11,0xad},{12,0x109},{11,0x8e},{12,0xfd},{12,0xe8},{13,0x190},{13,0x184},{13,0x17a},{14,0x1bd},{10,0x10},
    {10,0x6f},{9,0x36},{9,0x34},{10,0x64},{11,0xb8},{11,0xb2},{11,0xa0},{11,0x85},{12,0x101},{12,0xf4},{12,0xe4},{12,0xd9},{13,0x181},{13,0x16e},{14,0x2cb},{10,0xa},
    {10,0x62},{9,0x30},{10,0x5b},{10,0x58},{11,0xa5},{11,0x9d},{11,0x94},{12,0x105},{12,0xf8},{13,0x197},{13,0x18d},{13,0x174},{13,0x17c},{15,0x379},{15,0x374},{10,0x8},
    {10,0x55},{10,0x54},{10,0x51},{11,0x9f},{11,0x9c},{11,0x8f},{12,0x104},{12,0xf9},{13,0x1ab},{13,0x191},{13,0x188},{13,0x17f},{14,0x2d7},{14,0x2c9},{14,0x2c4},{10,0x7},
    {11,0x9a},{10,0x4c},{10,0x49},{11,0x8d},{11,0x83},{12,0x100},{12,0xf5},{13,0x1aa},{13,0x196},{13,0x18a},{13,0x180},{14,0x2df},{13,0x167},{14,0x2c6},{13,0x160},{11,0xb},
    {11,0x8b},{11,0x81},{10,0x43},{11,0x7d},{12,0xf7},{12,0xe9},{12,0xe5},{12,0xdb},{13,0x189},{14,0x2e7},{14,0x2e1},{14,0x2d0},{15,0x375},{15,0x372},{14,0x1b7},{10,0x4},
    {12,0xf3},{11,0x78},{11,0x76},{11,0x73},{12,0xe3},{12,0xdf},{13,0x18c},{14,0x2ea},{14,0x2e6},{14,0x2e0},{14,0x2d1},{14,0x2c8},{14,0x2c2},{13,0xdf},{14,0x1b4},{11,0x6},
    {12,0xca},{12,0xe0},{12,0xde},{12,0xda},{12,0xd8},{13,0x185},{13,0x182},{13,0x17d},{13,0x16c},{15,0x378},{14,0x1bb},{14,0x2c3},{14,0x1b8},{14,0x1b5},{16,0x6c0},{11,0x4},
    {14,0x2eb},{12,0xd3},{12,0xd2},{12,0xd0},{13,0x172},{13,0x17b},{14,0x2de},{14,0x2d3},{14,0x2ca},{16,0x6c7},{15,0x373},{15,0x36d},{15,0x36c},{17,0xd83},{15,0x361},{11,0x2},
    {13,0x179},{13,0x171},{11,0x66},{12,0xbb},{14,0x2d6},{14,0x2d2},{13,0x166},{14,0x2c7},{14,0x2c5},{15,0x362},{16,0x6c6},{15,0x367},{17,0xd82},{15,0x366},{14,0x1b2},{11,0x0},
    {9,0xc},{8,0xa},{8,0x7},{9,0xb},{9,0xa},{10,0x11},{10,0xb},{10,0x9},{11,0xd},{11,0xc},{11,0xa},{11,0x7},{11,0x5},{11,0x3},{11,0x1},{8,0x3},
};
inline constexpr HuffEntry kHuff24[256] = {
    {4,0xf},{4,0xd},{6,0x2e},{7,0x50},{8,0x92},{9,0x106},{9,0xf8},{10,0x1b2},{10,0x1aa},{11,0x29d},{11,0x28d},{11,0x289},{11,0x26d},{11,0x205},{12,0x408},{9,0x58},
    {4,0xe},{4,0xc},{5,0x15},{6,0x26},{7,0x47},{8,0x82},{8,0x7a},{9,0xd8},{9,0xd1},{9,0xc6},{10,0x147},{10,0x159},{10,0x13f},{10,0x129},{10,0x117},{8,0x2a},
    {6,0x2f},{5,0x16},{6,0x29},{7,0x4a},{7,0x44},{8,0x80},{8,0x78},{9,0xdd},{9,0xcf},{9,0xc2},{9,0xb6},{10,0x154},{10,0x13b},{10,0x127},{11,0x21d},{7,0x12},
    {7,0x51},{6,0x27},{7,0x4b},{7,0x46},{8,0x86},{8,0x7d},{8,0x74},{9,0xdc},{9,0xcc},{9,0xbe},{9,0xb2},{10,0x145},{10,0x137},{10,0x125},{10,0x10f},{7,0x10},
    {8,0x93},{7,0x48},{7,0x45},{8,0x87},{8,0x7f},{8,0x76},{8,0x70},{9,0xd2},{9,0xc8},{9,0xbc},{10,0x160},{10,0x143},{10,0x132},{10,0x11d},{11,0x21c},{7,0xe},
    {9,0x107},{7,0x42},{8,0x81},{8,0x7e},{8,0x77},{8,0x72},{9,0xd6},{9,0xca},{9,0xc0},{9,0xb4},{10,0x155},{10,0x13d},{10,0x12d},{10,0x119},{10,0x106},{7,0xc},
    {9,0xf9},{8,0x7b},{8,0x79},{8,0x75},{8,0x71},{9,0xd7},{9,0xce},{9,0xc3},{9,0xb9},{10,0x15b},{10,0x14a},{10,0x134},{10,0x123},{10,0x110},{11,0x208},{7,0xa},
    {10,0x1b3},{8,0x73},{8,0x6f},{8,0x6d},{9,0xd3},{9,0xcb},{9,0xc4},{9,0xbb},{10,0x161},{10,0x14c},{10,0x139},{10,0x12a},{10,0x11b},{11,0x213},{11,0x17d},{8,0x11},
    {10,0x1ab},{9,0xd4},{9,0xd0},{9,0xcd},{9,0xc9},{9,0xc1},{9,0xba},{9,0xb1},{9,0xa9},{10,0x140},{10,0x12f},{10,0x11e},{10,0x10c},{11,0x202},{11,0x179},{8,0x10},
    {10,0x14f},{9,0xc7},{9,0xc5},{9,0xbf},{9,0xbd},{9,0xb5},{9,0xae},{10,0x14d},{10,0x141},{10,0x131},{10,0x121},{10,0x113},{11,0x209},{11,0x17b},{11,0x173},{8,0xb},
    {11,0x29c},{9,0xb8},{9,0xb7},{9,0xb3},{9,0xaf},{10,0x158},{10,0x14b},{10,0x13a},{10,0x130},{10,0x122},{10,0x115},{11,0x212},{11,0x17f},{11,0x175},{11,0x16e},{8,0xa},
    {11,0x28c},{10,0x15a},{9,0xab},{9,0xa8},{9,0xa4},{10,0x13e},{10,0x135},{10,0x12b},{10,0x11f},{10,0x114},{10,0x107},{11,0x201},{11,0x177},{11,0x170},{11,0x16a},{8,0x6},
    {11,0x288},{10,0x142},{10,0x13c},{10,0x138},{10,0x133},{10,0x12e},{10,0x124},{10,0x11c},{10,0x10d},{10,0x105},{11,0x200},{11,0x178},{11,0x172},{11,0x16c},{11,0x167},{8,0x4},
    {11,0x26c},{10,0x12c},{10,0x128},{10,0x126},{10,0x120},{10,0x11a},{10,0x111},{10,0x10a},{11,0x203},{11,0x17c},{11,0x176},{11,0x171},{11,0x16d},{11,0x169},{11,0x165},{8,0x2},
    {12,0x409},{10,0x118},{10,0x116},{10,0x112},{10,0x10b},{10,0x108},{10,0x103},{11,0x17e},{11,0x17a},{11,0x174},{11,0x16f},{11,0x16b},{11,0x168},{11,0x166},{11,0x164},{8,0x0},
    {8,0x2b},{7,0x14},{7,0x13},{7,0x11},{7,0xf},{7,0xd},{7,0xb},{7,0x9},{7,0x7},{7,0x6},{7,0x4},{8,0x7},{8,0x5},{8,0x3},{8,0x1},{4,0x3},
};
inline constexpr HuffEntry kHuffQuadA[16] = {
    {1,0x1},{4,0x5},{4,0x4},{5,0x5},
    {4,0x6},{6,0x5},{5,0x4},{6,0x4},
    {4,0x7},{5,0x3},{5,0x6},{6,0x0},
    {5,0x7},{6,0x2},{6,0x3},{6,0x1},
};

// Exact 512-tap ISO/IEC 11172-3 Table B.3 synthesis window (D[0..256]; D[512-i] = (i%64==0) ? D[i] : -D[i])
inline constexpr float kSynthD[257] = {
     0.000000000f, -0.000015157f, -0.000015184f, -0.000015198f, -0.000015163f, -0.000015183f, -0.000015114f, -0.000030412f,
    -0.000030377f, -0.000030320f, -0.000030389f, -0.000045586f, -0.000045405f, -0.000060751f, -0.000060431f, -0.000075238f,
    -0.000076292f, -0.000092961f, -0.000107436f, -0.000107400f, -0.000122356f, -0.000137512f, -0.000152744f, -0.000168043f,
    -0.000198558f, -0.000213728f, -0.000244216f, -0.000259505f, -0.000290021f, -0.000320526f, -0.000366267f, -0.000396814f,
    -0.000442309f, -0.000472843f, -0.000533931f, -0.000579735f, -0.000625500f, -0.000686566f, -0.000747535f, -0.000808620f,
    -0.000884915f, -0.000961164f, -0.001037519f, -0.001113796f, -0.001205299f, -0.001296908f, -0.001388412f, -0.001479951f,
    -0.001586897f, -0.001693553f, -0.001785143f, -0.001907128f, -0.002014029f, -0.002120852f, -0.002242942f, -0.002349653f,
    -0.002456464f, -0.002578572f, -0.002685445f, -0.002792165f, -0.002898956f, -0.002990509f, -0.003082142f, -0.003173628f,
    +0.003250368f, +0.003326687f, +0.003387675f, +0.003433389f, +0.003463934f, +0.003479107f, +0.003479349f, +0.003463925f,
    +0.003418205f, +0.003372593f, +0.003280884f, +0.003174233f, +0.003052596f, +0.002884632f, +0.002702431f, +0.002491568f,
    +0.002227773f, +0.001933155f, +0.001615609f, +0.001264382f, +0.000868892f, +0.000441952f, -0.000030886f, -0.000550073f,
    -0.001099345f, -0.001694201f, -0.002334853f, -0.003006436f, -0.003723631f, -0.004486527f, -0.005295031f, -0.006119095f,
    -0.007003533f, -0.007919046f, -0.008865142f, -0.009841782f, -0.010848903f, -0.011886581f, -0.012939262f, -0.014022773f,
    -0.015121381f, -0.016235223f, -0.017349190f, -0.018463070f, -0.019576896f, -0.020690827f, -0.021789413f, -0.022857433f,
    -0.023910535f, -0.024932628f, -0.025909272f, -0.026839907f, -0.027725106f, -0.028533843f, -0.029281555f, -0.029937479f,
    -0.030532529f, -0.031005637f, -0.031387214f, -0.031661739f, -0.031814278f, -0.031844753f, -0.031738142f, -0.031478626f,
    +0.031082414f, +0.030517853f, +0.029785438f, +0.028885133f, +0.027801682f, +0.026535049f, +0.025085757f, +0.023422312f,
    +0.021576137f, +0.019531509f, +0.017257813f, +0.014801248f, +0.012116057f, +0.009232267f, +0.006135072f, +0.002827220f,
    -0.000686649f, -0.004398513f, -0.008316996f, -0.012422305f, -0.016708842f, -0.021179403f, -0.025817832f, -0.030609637f,
    -0.035553625f, -0.040634502f, -0.045837496f, -0.051132564f, -0.056534282f, -0.061996899f, -0.067520204f, -0.073059269f,
    -0.078628390f, -0.084182576f, -0.089706219f, -0.095168972f, -0.100540200f, -0.105819752f, -0.110946496f, -0.115921011f,
    -0.120696943f, -0.125259316f, -0.129562320f, -0.133590724f, -0.137298619f, -0.140670725f, -0.143676657f, -0.146255324f,
    -0.148422225f, -0.150115822f, -0.151306093f, -0.151962212f, -0.152069175f, -0.151596133f, -0.150497452f, -0.148773079f,
    -0.146362093f, -0.143264668f, -0.139450022f, -0.134887636f, -0.129577595f, -0.123473975f, -0.116577169f, -0.108856175f,
    +0.100311371f, +0.090927241f, +0.080688650f, +0.069595476f, +0.057617266f, +0.044784509f, +0.031082284f, +0.016509903f,
    +0.001068143f, -0.015228169f, -0.032379156f, -0.050354166f, -0.069168015f, -0.088775406f, -0.109161226f, -0.130308888f,
    -0.152206419f, -0.174790169f, -0.198058833f, -0.221984858f, -0.246505862f, -0.271590989f, -0.297210365f, -0.323318497f,
    -0.349869031f, -0.376800561f, -0.404083247f, -0.431656214f, -0.459473204f, -0.487472930f, -0.515609677f, -0.543823317f,
    -0.572036892f, -0.600219818f, -0.628295826f, -0.656219794f, -0.683914792f, -0.711319290f, -0.738372628f, -0.765029875f,
    -0.791213931f, -0.816863849f, -0.841949289f, -0.866363870f, -0.890091631f, -0.913055720f, -0.935195732f, -0.956481855f,
    -0.976852377f, -0.996246274f, -1.014617770f, -1.031937081f, -1.048157601f, -1.063217639f, -1.077117775f, -1.089782591f,
    -1.101211405f, -1.111373851f, -1.120223808f, -1.127747079f, -1.133927473f, -1.138764072f, -1.142212025f, -1.144287441f,
    +1.144989329f,
};

// Binary trie node for O(code_len) branchless-friendly Huffman decoding
struct HuffNode {
    int16_t child[2] = {-1, -1}; // >= 0: next node index; < 0: -(sym + 1)
};

struct HuffTree {
    std::vector<HuffNode> nodes;
    uint8_t dim = 0;

    void build(const HuffEntry* entries, uint8_t d) {
        dim = d;
        nodes.clear();
        nodes.push_back(HuffNode{});
        const uint32_t count = static_cast<uint32_t>(d) * d;
        for (uint32_t sym = 0; sym < count; ++sym) {
            const uint8_t len = entries[sym].len;
            const uint16_t code = entries[sym].code;
            int cur = 0;
            for (int b = len - 1; b >= 0; --b) {
                const int bit = (code >> b) & 1;
                if (b == 0) {
                    nodes[cur].child[bit] = static_cast<int16_t>(-(static_cast<int>(sym) + 1));
                } else {
                    if (nodes[cur].child[bit] < 0) {
                        int16_t next = static_cast<int16_t>(nodes.size());
                        nodes[cur].child[bit] = next;
                        nodes.push_back(HuffNode{});
                    }
                    cur = nodes[cur].child[bit];
                }
            }
        }
    }

    void build_linear(const HuffEntry* entries, uint32_t count) {
        dim = 0;
        nodes.clear();
        nodes.push_back(HuffNode{});
        for (uint32_t sym = 0; sym < count; ++sym) {
            const uint8_t len = entries[sym].len;
            const uint16_t code = entries[sym].code;
            int cur = 0;
            for (int b = len - 1; b >= 0; --b) {
                const int bit = (code >> b) & 1;
                if (b == 0) {
                    nodes[cur].child[bit] = static_cast<int16_t>(-(static_cast<int>(sym) + 1));
                } else {
                    if (nodes[cur].child[bit] < 0) {
                        int16_t next = static_cast<int16_t>(nodes.size());
                        nodes[cur].child[bit] = next;
                        nodes.push_back(HuffNode{});
                    }
                    cur = nodes[cur].child[bit];
                }
            }
        }
    }
};

struct BitReader {
    const uint8_t* data = nullptr;
    size_t         total_bits = 0;
    size_t         pos = 0;

    BitReader() = default;
    BitReader(const uint8_t* d, size_t nbytes) : data(d), total_bits(nbytes * 8u), pos(0) {}

    size_t bits_left() const { return pos < total_bits ? (total_bits - pos) : 0; }

    uint32_t read_bits(uint32_t n) {
        uint32_t v = 0;
        for (uint32_t i = 0; i < n; ++i) {
            v <<= 1;
            if (pos < total_bits) {
                v |= (data[pos >> 3] >> (7u - (pos & 7u))) & 1u;
                ++pos;
            }
        }
        return v;
    }

    uint32_t read_bit() {
        if (pos >= total_bits) return 0;
        const uint32_t b = (data[pos >> 3] >> (7u - (pos & 7u))) & 1u;
        ++pos;
        return b;
    }

    int decode_huff(const HuffTree& tree, size_t end_bit) {
        if (tree.nodes.empty()) return 0;
        int cur = 0;
        for (int depth = 0; depth < 24; ++depth) {
            if (pos >= end_bit || pos >= total_bits) return -1;
            const uint32_t b = read_bit();
            const int16_t nxt = tree.nodes[cur].child[b];
            if (nxt < 0) return -(nxt + 1);
            cur = nxt;
        }
        return -1;
    }
};

// Shared precomputed tables (initialized once)
struct StaticTables {
    HuffTree pair_trees[16]; // 1..15 unique trees indexed via kTreeMap[0..31]
    HuffTree quad_a;
    float    pow43[8207]{};
    float    win[4][36]{};
    float    win_short[12]{};
    float    cos36[36][18]{};
    float    cos12[12][6]{};
    float    synth_cos[64][32]{};
    float    synth_d[512]{};
    float    alias_cs[8]{};
    float    alias_ca[8]{};
    float    is_ratio_l[7]{};
    float    is_ratio_r[7]{};

    static inline constexpr uint8_t kTreeMap[32] = {
        0, 1, 2, 3, 0, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0, 13,
        14, 14, 14, 14, 14, 14, 14, 14, 15, 15, 15, 15, 15, 15, 15, 15
    };

    StaticTables() {
        pair_trees[1].build(kHuff1, 2);
        pair_trees[2].build(kHuff2, 3);
        pair_trees[3].build(kHuff3, 3);
        pair_trees[4].build(kHuff5, 4);
        pair_trees[5].build(kHuff6, 4);
        pair_trees[6].build(kHuff7, 6);
        pair_trees[7].build(kHuff8, 6);
        pair_trees[8].build(kHuff9, 6);
        pair_trees[9].build(kHuff10, 8);
        pair_trees[10].build(kHuff11, 8);
        pair_trees[11].build(kHuff12, 8);
        pair_trees[12].build(kHuff13, 16);
        pair_trees[13].build(kHuff15, 16);
        pair_trees[14].build(kHuff16, 16);
        pair_trees[15].build(kHuff24, 16);
        quad_a.build_linear(kHuffQuadA, 16);

        for (int i = 0; i < 8207; ++i) {
            pow43[i] = static_cast<float>(std::pow(static_cast<double>(i), 4.0 / 3.0));
        }

        // ISO/IEC 11172-3 §2.4.3.4.10.2 IMDCT windows
        for (int i = 0; i < 36; ++i) {
            win[0][i] = static_cast<float>(std::sin(kPi / 36.0 * (i + 0.5)));
        }
        for (int i = 0; i < 18; ++i) win[1][i] = win[0][i];
        for (int i = 18; i < 24; ++i) win[1][i] = 1.0f;
        for (int i = 24; i < 30; ++i) win[1][i] = static_cast<float>(std::sin(kPi / 12.0 * (i - 18 + 0.5)));
        for (int i = 30; i < 36; ++i) win[1][i] = 0.0f;

        for (int i = 0; i < 6; ++i) win[3][i] = 0.0f;
        for (int i = 6; i < 12; ++i) win[3][i] = static_cast<float>(std::sin(kPi / 12.0 * (i - 6 + 0.5)));
        for (int i = 12; i < 18; ++i) win[3][i] = 1.0f;
        for (int i = 18; i < 36; ++i) win[3][i] = win[0][i];

        for (int i = 0; i < 12; ++i) {
            win_short[i] = static_cast<float>(std::sin(kPi / 12.0 * (i + 0.5)));
        }

        for (int n = 0; n < 36; ++n) {
            for (int k = 0; k < 18; ++k) {
                cos36[n][k] = static_cast<float>(std::cos(kPi / 72.0 * (2 * n + 19) * (2 * k + 1)));
            }
        }
        for (int n = 0; n < 12; ++n) {
            for (int k = 0; k < 6; ++k) {
                cos12[n][k] = static_cast<float>(std::cos(kPi / 24.0 * (2 * n + 7) * (2 * k + 1)));
            }
        }
        for (int i = 0; i < 64; ++i) {
            for (int k = 0; k < 32; ++k) {
                synth_cos[i][k] = static_cast<float>(std::cos(kPi / 64.0 * (16 + i) * (2 * k + 1)));
            }
        }
        for (int i = 0; i <= 256; ++i) synth_d[i] = kSynthD[i];
        for (int i = 1; i < 256; ++i) {
            synth_d[512 - i] = ((i & 63) == 0) ? kSynthD[i] : -kSynthD[i];
        }

        static constexpr double kCi[8] = {
            -0.6, -0.535, -0.33, -0.185, -0.095, -0.041, -0.0142, -0.0037
        };
        for (int i = 0; i < 8; ++i) {
            const double d = std::sqrt(1.0 + kCi[i] * kCi[i]);
            alias_cs[i] = static_cast<float>(1.0 / d);
            alias_ca[i] = static_cast<float>(kCi[i] / d);
        }
        for (int p = 0; p < 7; ++p) {
            if (p == 6) {
                is_ratio_l[p] = 1.0f;
                is_ratio_r[p] = 0.0f;
            } else {
                const double t = std::tan(p * kPi / 12.0);
                is_ratio_l[p] = static_cast<float>(t / (1.0 + t));
                is_ratio_r[p] = static_cast<float>(1.0 / (1.0 + t));
            }
        }
    }
};

inline const StaticTables& tables() {
    static const StaticTables t;
    return t;
}

struct GranuleInfo {
    uint16_t part2_3_length = 0;
    uint16_t big_values = 0;
    uint8_t  global_gain = 0;
    uint16_t scalefac_compress = 0;
    bool     window_switching = false;
    uint8_t  block_type = 0;
    bool     mixed_block = false;
    uint8_t  table_select[3]{};
    uint8_t  subblock_gain[3]{};
    uint8_t  region0_count = 0;
    uint8_t  region1_count = 0;
    bool     preflag = false;
    bool     scalefac_scale = false;
    uint8_t  count1table_select = 0;

    uint8_t  scf_l[23]{};
    uint8_t  scf_s[13][3]{};
    uint8_t  is_max_l[23]{};      // illegal intensity position (MPEG-2)
    uint8_t  is_max_s[13][3]{};
    int      rzero = 0;           // first zero spectral line
};

} // namespace mp3_detail

// ============================================================================
// MPEG-1 / MPEG-2 / MPEG-2.5 Layer III Audio Decoder
// ============================================================================
class Mp3AudioDecoder final : public AudioDecoder {
public:
    bool open(const StreamInfo& stream) override {
        if (stream.codec != CodecId::Mp3) return false;
        stream_ = stream;
        reset();
        return true;
    }

    void reset() override {
        reservoir_.clear();
        std::memset(overlap_, 0, sizeof(overlap_));
        std::memset(synth_v_, 0, sizeof(synth_v_));
        synth_off_[0] = synth_off_[1] = 0;
        last_rate_ = stream_.sample_rate;
        last_ch_ = stream_.channels;
        seen_audio_ = false;
    }

    bool decode(const Packet& pkt, AudioFrame& out) override {
        out.samples.clear();
        out.frames = 0;
        out.pts_us = pkt.pts_us;
        out.sample_rate = last_rate_;
        out.channels = last_ch_;
        if (pkt.data.size() < 4) return false;

        const uint8_t* p = pkt.data.data();
        size_t len = pkt.data.size();
        size_t off = 0;
        while (off + 4 <= len) {
            mp3_detail::FrameHeader hdr{};
            if (!mp3_detail::parse_header(p + off, hdr)) {
                ++off;
                continue;
            }
            if (off + hdr.frame_bytes > len) break;
            if (!seen_audio_ && mp3_detail::is_vbr_tag_frame(p + off, hdr)) {
                off += hdr.frame_bytes;
                continue;
            }
            if (out.frames == 0) {
                out.sample_rate = hdr.sample_rate;
                out.channels = hdr.channels;
            } else if (hdr.sample_rate != out.sample_rate || hdr.channels != out.channels) {
                break;
            }
            last_rate_ = hdr.sample_rate;
            last_ch_ = hdr.channels;
            seen_audio_ = true;
            decode_frame(p + off, hdr, out);
            off += hdr.frame_bytes;
        }
        if (out.channels > 0) {
            out.frames = static_cast<uint32_t>(out.samples.size() / out.channels);
        }
        return out.frames > 0;
    }

private:
    static constexpr size_t kMaxReservoir = 2048;

    void decode_frame(const uint8_t* frame, const mp3_detail::FrameHeader& hdr, AudioFrame& out) {
        const size_t si_off = 4u + (hdr.has_crc ? 2u : 0u);
        const size_t si_bytes = (hdr.version == 0u)
            ? (hdr.channels == 1u ? 17u : 32u)
            : (hdr.channels == 1u ? 9u : 17u);
        if (si_off + si_bytes > hdr.frame_bytes) return;
        const size_t main_bytes = hdr.frame_bytes - (si_off + si_bytes);
        const uint8_t* main_ptr = frame + si_off + si_bytes;

        mp3_detail::BitReader sbr(frame + si_off, si_bytes);
        uint32_t main_data_begin = 0;
        uint8_t scfsi[2][4]{};
        mp3_detail::GranuleInfo gr_info[2][2]{};

        if (hdr.version == 0u) {
            main_data_begin = sbr.read_bits(9);
            (void)sbr.read_bits(hdr.channels == 1u ? 5u : 3u); // private_bits
            for (uint8_t ch = 0; ch < hdr.channels; ++ch) {
                for (int b = 0; b < 4; ++b) scfsi[ch][b] = static_cast<uint8_t>(sbr.read_bit());
            }
            for (uint8_t gr = 0; gr < 2; ++gr) {
                for (uint8_t ch = 0; ch < hdr.channels; ++ch) {
                    auto& g = gr_info[gr][ch];
                    g.part2_3_length = static_cast<uint16_t>(sbr.read_bits(12));
                    g.big_values = static_cast<uint16_t>(sbr.read_bits(9));
                    if (g.big_values > 288u) g.big_values = 288u;
                    g.global_gain = static_cast<uint8_t>(sbr.read_bits(8));
                    g.scalefac_compress = static_cast<uint16_t>(sbr.read_bits(4));
                    g.window_switching = sbr.read_bit() != 0;
                    if (g.window_switching) {
                        g.block_type = static_cast<uint8_t>(sbr.read_bits(2));
                        g.mixed_block = sbr.read_bit() != 0;
                        g.table_select[0] = static_cast<uint8_t>(sbr.read_bits(5));
                        g.table_select[1] = static_cast<uint8_t>(sbr.read_bits(5));
                        g.table_select[2] = 0;
                        for (int w = 0; w < 3; ++w) g.subblock_gain[w] = static_cast<uint8_t>(sbr.read_bits(3));
                        g.region0_count = (g.block_type == 2u && !g.mixed_block) ? 8u : 7u;
                        g.region1_count = static_cast<uint8_t>(20u - g.region0_count);
                    } else {
                        g.block_type = 0;
                        g.mixed_block = false;
                        for (int r = 0; r < 3; ++r) g.table_select[r] = static_cast<uint8_t>(sbr.read_bits(5));
                        g.region0_count = static_cast<uint8_t>(sbr.read_bits(4));
                        g.region1_count = static_cast<uint8_t>(sbr.read_bits(3));
                    }
                    g.preflag = sbr.read_bit() != 0;
                    g.scalefac_scale = sbr.read_bit() != 0;
                    g.count1table_select = static_cast<uint8_t>(sbr.read_bit());
                }
            }
        } else {
            main_data_begin = sbr.read_bits(8);
            (void)sbr.read_bits(hdr.channels == 1u ? 1u : 2u);
            for (uint8_t ch = 0; ch < hdr.channels; ++ch) {
                auto& g = gr_info[0][ch];
                g.part2_3_length = static_cast<uint16_t>(sbr.read_bits(12));
                g.big_values = static_cast<uint16_t>(sbr.read_bits(9));
                if (g.big_values > 288u) g.big_values = 288u;
                g.global_gain = static_cast<uint8_t>(sbr.read_bits(8));
                g.scalefac_compress = static_cast<uint16_t>(sbr.read_bits(9));
                g.window_switching = sbr.read_bit() != 0;
                if (g.window_switching) {
                    g.block_type = static_cast<uint8_t>(sbr.read_bits(2));
                    g.mixed_block = sbr.read_bit() != 0;
                    g.table_select[0] = static_cast<uint8_t>(sbr.read_bits(5));
                    g.table_select[1] = static_cast<uint8_t>(sbr.read_bits(5));
                    g.table_select[2] = 0;
                    for (int w = 0; w < 3; ++w) g.subblock_gain[w] = static_cast<uint8_t>(sbr.read_bits(3));
                    g.region0_count = (g.block_type == 2u && !g.mixed_block) ? 8u : 7u;
                    g.region1_count = static_cast<uint8_t>(20u - g.region0_count);
                } else {
                    g.block_type = 0;
                    g.mixed_block = false;
                    for (int r = 0; r < 3; ++r) g.table_select[r] = static_cast<uint8_t>(sbr.read_bits(5));
                    g.region0_count = static_cast<uint8_t>(sbr.read_bits(4));
                    g.region1_count = static_cast<uint8_t>(sbr.read_bits(3));
                }
                g.scalefac_scale = sbr.read_bit() != 0;
                g.count1table_select = static_cast<uint8_t>(sbr.read_bit());
            }
        }

        // Assemble main_data from bit reservoir + current frame's main_data
        const bool have_reservoir = (main_data_begin <= reservoir_.size());
        main_buf_.clear();
        if (have_reservoir) {
            if (main_data_begin > 0) {
                main_buf_.insert(main_buf_.end(), reservoir_.end() - static_cast<std::ptrdiff_t>(main_data_begin),
                                 reservoir_.end());
            }
            main_buf_.insert(main_buf_.end(), main_ptr, main_ptr + main_bytes);
        }

        // Update bit reservoir with current frame's main_data (keep last kMaxReservoir bytes)
        reservoir_.insert(reservoir_.end(), main_ptr, main_ptr + main_bytes);
        if (reservoir_.size() > kMaxReservoir) {
            reservoir_.erase(reservoir_.begin(),
                             reservoir_.begin() + static_cast<std::ptrdiff_t>(reservoir_.size() - kMaxReservoir));
        }

        if (!have_reservoir) {
            // Incomplete reservoir (e.g. first frame right after seek): emit silence for this frame
            out.samples.insert(out.samples.end(),
                               static_cast<size_t>(hdr.samples_per_frame) * hdr.channels, 0.0f);
            return;
        }

        // Build cumulative SFB tables for this frame's sample rate
        uint16_t sfb_l[23]{};
        uint16_t sfb_s[14]{};
        for (int i = 0; i < 22; ++i) sfb_l[i + 1] = static_cast<uint16_t>(sfb_l[i] + mp3_detail::kSfbLongWidth[hdr.sfb_table_idx][i]);
        for (int i = 0; i < 13; ++i) sfb_s[i + 1] = static_cast<uint16_t>(sfb_s[i] + mp3_detail::kSfbShortWidth[hdr.sfb_table_idx][i]);

        mp3_detail::BitReader mbr(main_buf_.data(), main_buf_.size());
        const size_t base_out = out.samples.size();
        out.samples.resize(base_out + static_cast<size_t>(hdr.samples_per_frame) * hdr.channels, 0.0f);

        for (uint8_t gr = 0; gr < hdr.granules; ++gr) {
            float xr[2][576]{};
            int16_t is_buf[2][576]{};

            for (uint8_t ch = 0; ch < hdr.channels; ++ch) {
                auto& g = gr_info[gr][ch];
                const size_t gr_start = mbr.pos;
                const size_t gr_end = std::min(mbr.total_bits, gr_start + g.part2_3_length);

                if (hdr.version == 0u) {
                    decode_scf_mpeg1(mbr, g, gr, scfsi[ch], gr == 1 ? &gr_info[0][ch] : nullptr);
                } else {
                    const bool is_ch1 = (ch == 1u && hdr.mode == 1u && (hdr.mode_ext & 1u) != 0u);
                    decode_scf_mpeg2(mbr, g, is_ch1);
                }
                decode_huffman(mbr, gr_end, hdr, g, sfb_l, sfb_s, is_buf[ch]);
                mbr.pos = gr_end;
                requantize(hdr, g, sfb_l, sfb_s, is_buf[ch], xr[ch]);
            }

            if (hdr.channels == 2u && hdr.mode == 1u && (hdr.mode_ext & 3u) != 0u) {
                apply_joint_stereo(hdr, gr_info[gr][0], gr_info[gr][1], sfb_l, sfb_s, xr);
            }

            float pcm_ch[2][576]{};
            for (uint8_t ch = 0; ch < hdr.channels; ++ch) {
                auto& g = gr_info[gr][ch];
                if (g.window_switching && g.block_type == 2u) {
                    reorder_short(hdr, g, sfb_s, xr[ch]);
                }
                alias_reduction(g, xr[ch]);
                float sb_out[32][18]{};
                imdct_and_overlap(ch, g, xr[ch], sb_out);
                polyphase_synth(ch, sb_out, pcm_ch[ch]);
            }

            const size_t gr_off = base_out + static_cast<size_t>(gr) * 576u * hdr.channels;
            if (hdr.channels == 1u) {
                std::memcpy(out.samples.data() + gr_off, pcm_ch[0], 576u * sizeof(float));
            } else {
                float* dst = out.samples.data() + gr_off;
                for (int i = 0; i < 576; ++i) {
                    dst[i * 2]     = pcm_ch[0][i];
                    dst[i * 2 + 1] = pcm_ch[1][i];
                }
            }
        }
    }

    static void decode_scf_mpeg1(mp3_detail::BitReader& br, mp3_detail::GranuleInfo& g,
                                 uint8_t gr, const uint8_t scfsi[4],
                                 const mp3_detail::GranuleInfo* prev) {
        const uint32_t slen1 = mp3_detail::kSlen1[g.scalefac_compress & 15u];
        const uint32_t slen2 = mp3_detail::kSlen2[g.scalefac_compress & 15u];
        if (g.window_switching && g.block_type == 2u) {
            if (g.mixed_block) {
                for (int s = 0; s < 8; ++s) g.scf_l[s] = static_cast<uint8_t>(br.read_bits(slen1));
                for (int s = 3; s < 6; ++s)
                    for (int w = 0; w < 3; ++w) g.scf_s[s][w] = static_cast<uint8_t>(br.read_bits(slen1));
                for (int s = 6; s < 12; ++s)
                    for (int w = 0; w < 3; ++w) g.scf_s[s][w] = static_cast<uint8_t>(br.read_bits(slen2));
            } else {
                for (int s = 0; s < 6; ++s)
                    for (int w = 0; w < 3; ++w) g.scf_s[s][w] = static_cast<uint8_t>(br.read_bits(slen1));
                for (int s = 6; s < 12; ++s)
                    for (int w = 0; w < 3; ++w) g.scf_s[s][w] = static_cast<uint8_t>(br.read_bits(slen2));
            }
            for (int w = 0; w < 3; ++w) g.scf_s[12][w] = 0;
        } else {
            static constexpr int kBandStart[4] = {0, 6, 11, 16};
            static constexpr int kBandEnd[4]   = {6, 11, 16, 21};
            for (int b = 0; b < 4; ++b) {
                const uint32_t slen = (b < 2) ? slen1 : slen2;
                if (gr == 1u && scfsi[b] != 0u && prev) {
                    for (int s = kBandStart[b]; s < kBandEnd[b]; ++s) g.scf_l[s] = prev->scf_l[s];
                } else {
                    for (int s = kBandStart[b]; s < kBandEnd[b]; ++s) {
                        g.scf_l[s] = static_cast<uint8_t>(br.read_bits(slen));
                    }
                }
            }
            g.scf_l[21] = 0;
        }
    }

    static void decode_scf_mpeg2(mp3_detail::BitReader& br, mp3_detail::GranuleInfo& g, bool is_ch1) {
        const uint32_t sc = g.scalefac_compress;
        uint32_t slen[4]{};
        int part_idx = 0;
        if (!is_ch1) {
            if (sc < 400u) {
                slen[0] = (sc >> 4) / 5u;
                slen[1] = (sc >> 4) % 5u;
                slen[2] = (sc & 15u) >> 2;
                slen[3] = sc & 3u;
                g.preflag = false;
                part_idx = 0;
            } else if (sc < 500u) {
                const uint32_t s = sc - 400u;
                slen[0] = (s >> 2) / 5u;
                slen[1] = (s >> 2) % 5u;
                slen[2] = s & 3u;
                slen[3] = 0;
                g.preflag = false;
                part_idx = 1;
            } else {
                const uint32_t s = sc - 500u;
                slen[0] = s / 3u;
                slen[1] = s % 3u;
                slen[2] = 0;
                slen[3] = 0;
                g.preflag = true;
                part_idx = 2;
            }
        } else {
            const uint32_t is_sc = sc >> 1;
            g.preflag = false;
            if (is_sc < 180u) {
                slen[0] = is_sc / 36u;
                slen[1] = (is_sc % 36u) / 6u;
                slen[2] = is_sc % 6u;
                slen[3] = 0;
                part_idx = 3;
            } else if (is_sc < 244u) {
                const uint32_t s = is_sc - 180u;
                slen[0] = (s & 63u) >> 4;
                slen[1] = (s & 15u) >> 2;
                slen[2] = s & 3u;
                slen[3] = 0;
                part_idx = 4;
            } else {
                const uint32_t s = is_sc - 244u;
                slen[0] = s / 3u;
                slen[1] = s % 3u;
                slen[2] = 0;
                slen[3] = 0;
                part_idx = 5;
            }
        }

        const int bt_cat = (g.window_switching && g.block_type == 2u) ? (g.mixed_block ? 2 : 1) : 0;
        uint8_t vals[40]{};
        uint8_t maxv[40]{};
        int idx = 0;
        for (int p = 0; p < 4; ++p) {
            const int cnt = mp3_detail::kMpeg2SfbParts[part_idx][bt_cat][p];
            const uint8_t mx = static_cast<uint8_t>((1u << slen[p]) - 1u);
            for (int k = 0; k < cnt && idx < 40; ++k) {
                vals[idx] = static_cast<uint8_t>(br.read_bits(slen[p]));
                maxv[idx] = mx;
                ++idx;
            }
        }

        int pos = 0;
        if (bt_cat == 0) {
            for (int s = 0; s < 21; ++s) { g.scf_l[s] = vals[pos]; g.is_max_l[s] = maxv[pos]; ++pos; }
            g.scf_l[21] = 0; g.is_max_l[21] = 0;
        } else if (bt_cat == 1) {
            for (int s = 0; s < 12; ++s)
                for (int w = 0; w < 3; ++w) { g.scf_s[s][w] = vals[pos]; g.is_max_s[s][w] = maxv[pos]; ++pos; }
            for (int w = 0; w < 3; ++w) { g.scf_s[12][w] = 0; g.is_max_s[12][w] = 0; }
        } else {
            for (int s = 0; s < 6; ++s) { g.scf_l[s] = vals[pos]; g.is_max_l[s] = maxv[pos]; ++pos; }
            for (int s = 3; s < 12; ++s)
                for (int w = 0; w < 3; ++w) { g.scf_s[s][w] = vals[pos]; g.is_max_s[s][w] = maxv[pos]; ++pos; }
            for (int w = 0; w < 3; ++w) { g.scf_s[12][w] = 0; g.is_max_s[12][w] = 0; }
        }
    }

    static void decode_huffman(mp3_detail::BitReader& br, size_t end_bit,
                               const mp3_detail::FrameHeader&,
                               mp3_detail::GranuleInfo& g,
                               const uint16_t sfb_l[23], const uint16_t sfb_s[14],
                               int16_t is[576]) {
        const auto& tbl = mp3_detail::tables();
        int region1_start = 0;
        int region2_start = 576;
        if (g.window_switching && g.block_type == 2u) {
            if (g.mixed_block) {
                region1_start = 36;
            } else {
                region1_start = static_cast<int>(sfb_s[3]) * 3;
            }
            region2_start = 576;
        } else if (g.window_switching) {
            region1_start = sfb_l[8];
            region2_start = 576;
        } else {
            const int r0 = std::min(21, static_cast<int>(g.region0_count) + 1);
            const int r1 = std::min(22, r0 + static_cast<int>(g.region1_count) + 1);
            region1_start = sfb_l[r0];
            region2_start = sfb_l[r1];
        }

        const int big_end = std::min(576, static_cast<int>(g.big_values) * 2);
        int i = 0;
        while (i + 1 < big_end && br.pos < end_bit) {
            const int reg = (i < region1_start) ? 0 : ((i < region2_start) ? 1 : 2);
            const uint8_t tsel = g.table_select[reg] & 31u;
            const uint8_t tid = mp3_detail::StaticTables::kTreeMap[tsel];
            if (tid == 0) {
                is[i] = 0;
                is[i + 1] = 0;
                i += 2;
                continue;
            }
            const auto& tree = tbl.pair_trees[tid];
            const int sym = br.decode_huff(tree, end_bit);
            if (sym < 0) break;
            int x = sym / tree.dim;
            int y = sym % tree.dim;
            const uint8_t lb = mp3_detail::kHuffLinbits[tsel];
            if (x == 15 && lb > 0) x += static_cast<int>(br.read_bits(lb));
            if (x != 0 && br.read_bit()) x = -x;
            if (y == 15 && lb > 0) y += static_cast<int>(br.read_bits(lb));
            if (y != 0 && br.read_bit()) y = -y;
            is[i] = static_cast<int16_t>(x);
            is[i + 1] = static_cast<int16_t>(y);
            i += 2;
        }

        // Count1 region (quadruples of {-1, 0, +1})
        while (i + 4 <= 576 && br.pos < end_bit) {
            int sym = 0;
            if (g.count1table_select == 0u) {
                sym = br.decode_huff(tbl.quad_a, end_bit);
                if (sym < 0) break;
            } else {
                if (br.pos + 4u > end_bit) break;
                sym = static_cast<int>(~br.read_bits(4)) & 0x0F;
            }
            int q[4] = {(sym >> 3) & 1, (sym >> 2) & 1, (sym >> 1) & 1, sym & 1};
            for (int k = 0; k < 4; ++k) {
                if (q[k] && br.pos < end_bit && br.read_bit()) q[k] = -1;
                is[i + k] = static_cast<int16_t>(q[k]);
            }
            i += 4;
        }
        g.rzero = i;
    }

    static void requantize(const mp3_detail::FrameHeader& hdr, const mp3_detail::GranuleInfo& g,
                           const uint16_t sfb_l[23], const uint16_t sfb_s[14],
                           const int16_t is[576], float xr[576]) {
        const auto& tbl = mp3_detail::tables();
        const float sf_mult = g.scalefac_scale ? 1.0f : 0.5f;
        const float base_exp = 0.25f * (static_cast<float>(g.global_gain) - 210.0f);

        auto dequant = [&](int16_t v, float gain) -> float {
            if (v == 0) return 0.0f;
            const int av = v < 0 ? -v : v;
            const float mag = (av < 8207) ? tbl.pow43[av] : static_cast<float>(std::pow(static_cast<double>(av), 4.0 / 3.0));
            return (v < 0 ? -mag : mag) * gain;
        };

        if (g.window_switching && g.block_type == 2u) {
            int line = 0;
            int sfb_start = 0;
            if (g.mixed_block) {
                // First 36 lines are long
                const int long_bands = (hdr.version == 0u) ? 8 : (hdr.sfb_table_idx == 8u ? 3 : 6);
                for (int s = 0; s < long_bands && line < 36; ++s) {
                    const int end = std::min<int>(36, sfb_l[s + 1]);
                    const float gain = std::pow(2.0f, base_exp - sf_mult * (g.scf_l[s] + (g.preflag ? mp3_detail::kPretab[s] : 0)));
                    for (; line < end; ++line) xr[line] = dequant(is[line], gain);
                }
                while (sfb_start < 13 && static_cast<int>(sfb_s[sfb_start]) * 3 < 36) ++sfb_start;
                line = static_cast<int>(sfb_s[sfb_start]) * 3;
            }
            for (int s = sfb_start; s < 13 && line < 576; ++s) {
                const int wlen = sfb_s[s + 1] - sfb_s[s];
                for (int w = 0; w < 3 && line < 576; ++w) {
                    const float gain = std::pow(2.0f, base_exp - 2.0f * g.subblock_gain[w] - sf_mult * g.scf_s[s][w]);
                    for (int k = 0; k < wlen && line < 576; ++k, ++line) {
                        xr[line] = dequant(is[line], gain);
                    }
                }
            }
        } else {
            for (int s = 0; s < 22; ++s) {
                const int beg = sfb_l[s];
                const int end = std::min<int>(576, sfb_l[s + 1]);
                const float gain = std::pow(2.0f, base_exp - sf_mult * (g.scf_l[s] + (g.preflag ? mp3_detail::kPretab[s] : 0)));
                for (int i = beg; i < end; ++i) {
                    xr[i] = dequant(is[i], gain);
                }
            }
        }
    }

    static void apply_joint_stereo(const mp3_detail::FrameHeader& hdr,
                                   const mp3_detail::GranuleInfo& g0,
                                   const mp3_detail::GranuleInfo& g1,
                                   const uint16_t sfb_l[23], const uint16_t sfb_s[14],
                                   float xr[2][576]) {
        const auto& tbl = mp3_detail::tables();
        const bool ms_stereo = (hdr.mode_ext & 2u) != 0u;
        const bool i_stereo = (hdr.mode_ext & 1u) != 0u;
        constexpr float kInvSqrt2 = 0.7071067811865475f;

        bool is_bound[576]{}; // true if intensity-coded (do NOT apply M/S)

        if (i_stereo) {
            auto apply_is_line = [&](int idx, uint8_t is_pos, uint8_t is_max) {
                const float s = xr[0][idx];
                if (hdr.version == 0u) {
                    if (is_pos >= 7u) return; // illegal position -> M/S or L/R
                    xr[0][idx] = s * tbl.is_ratio_l[is_pos];
                    xr[1][idx] = s * tbl.is_ratio_r[is_pos];
                    is_bound[idx] = true;
                } else {
                    if (is_pos == is_max) return;
                    const float io = (g1.scalefac_compress & 1u) ? 0.7071067811865475f : 0.8408964152537146f;
                    const float k = std::pow(io, static_cast<float>((is_pos + 1u) >> 1));
                    if (is_pos == 0u) {
                        xr[0][idx] = s;
                        xr[1][idx] = s;
                    } else if (is_pos & 1u) {
                        xr[0][idx] = s;
                        xr[1][idx] = s * k;
                    } else {
                        xr[0][idx] = s * k;
                        xr[1][idx] = s;
                    }
                    is_bound[idx] = true;
                }
            };

            if (g0.window_switching && g0.block_type == 2u) {
                // Find last non-zero short band per window in channel 1
                int sfb_start = 0;
                if (g0.mixed_block) {
                    while (sfb_start < 13 && static_cast<int>(sfb_s[sfb_start]) * 3 < 36) ++sfb_start;
                }
                for (int w = 0; w < 3; ++w) {
                    int bound_sfb = sfb_start;
                    for (int s = 12; s >= sfb_start; --s) {
                        const int base = static_cast<int>(sfb_s[s]) * 3 + w * (sfb_s[s + 1] - sfb_s[s]);
                        const int wlen = sfb_s[s + 1] - sfb_s[s];
                        bool nonzero = false;
                        for (int k = 0; k < wlen && base + k < 576; ++k) {
                            if (xr[1][base + k] != 0.0f) { nonzero = true; break; }
                        }
                        if (nonzero) { bound_sfb = s + 1; break; }
                    }
                    for (int s = bound_sfb; s < 13; ++s) {
                        const int wlen = sfb_s[s + 1] - sfb_s[s];
                        const int base = static_cast<int>(sfb_s[s]) * 3 + w * wlen;
                        const uint8_t pos = g1.scf_s[s][w];
                        const uint8_t mx = g1.is_max_s[s][w];
                        for (int k = 0; k < wlen && base + k < 576; ++k) {
                            apply_is_line(base + k, pos, mx);
                        }
                    }
                }
            } else {
                // Long block: find last non-zero line in ch 1
                int last_nz = -1;
                for (int i = 575; i >= 0; --i) {
                    if (xr[1][i] != 0.0f) { last_nz = i; break; }
                }
                int bound_sfb = 0;
                while (bound_sfb < 22 && static_cast<int>(sfb_l[bound_sfb]) <= last_nz) ++bound_sfb;
                for (int s = bound_sfb; s < 22; ++s) {
                    const int beg = sfb_l[s];
                    const int end = std::min<int>(576, sfb_l[s + 1]);
                    const uint8_t pos = g1.scf_l[s];
                    const uint8_t mx = g1.is_max_l[s];
                    for (int i = beg; i < end; ++i) apply_is_line(i, pos, mx);
                }
            }
        }

        if (ms_stereo) {
            for (int i = 0; i < 576; ++i) {
                if (is_bound[i]) continue;
                const float m = xr[0][i];
                const float s = xr[1][i];
                xr[0][i] = (m + s) * kInvSqrt2;
                xr[1][i] = (m - s) * kInvSqrt2;
            }
        }
    }

    static void reorder_short(const mp3_detail::FrameHeader&, const mp3_detail::GranuleInfo& g,
                              const uint16_t sfb_s[14], float xr[576]) {
        float tmp[576];
        std::memcpy(tmp, xr, sizeof(tmp));
        int sfb_start = 0;
        if (g.mixed_block) {
            while (sfb_start < 13 && static_cast<int>(sfb_s[sfb_start]) * 3 < 36) ++sfb_start;
        }
        for (int s = sfb_start; s < 13; ++s) {
            const int start = sfb_s[s];
            const int wlen = sfb_s[s + 1] - start;
            for (int w = 0; w < 3; ++w) {
                const int src_base = start * 3 + w * wlen;
                for (int k = 0; k < wlen; ++k) {
                    const int dst_idx = (start + k) * 3 + w;
                    if (dst_idx < 576 && src_base + k < 576) {
                        xr[dst_idx] = tmp[src_base + k];
                    }
                }
            }
        }
    }

    static void alias_reduction(const mp3_detail::GranuleInfo& g, float xr[576]) {
        const auto& tbl = mp3_detail::tables();
        int sb_max = 31;
        if (g.window_switching && g.block_type == 2u) {
            if (!g.mixed_block) return;
            sb_max = 1; // only boundary between subband 0 and subband 1
        }
        for (int sb = 0; sb < sb_max; ++sb) {
            const int base = (sb + 1) * 18;
            for (int i = 0; i < 8; ++i) {
                const float bu = xr[base - 1 - i];
                const float bd = xr[base + i];
                xr[base - 1 - i] = bu * tbl.alias_cs[i] - bd * tbl.alias_ca[i];
                xr[base + i]     = bd * tbl.alias_cs[i] + bu * tbl.alias_ca[i];
            }
        }
    }

    void imdct_and_overlap(uint8_t ch, const mp3_detail::GranuleInfo& g,
                           const float xr[576], float sb_out[32][18]) {
        const auto& tbl = mp3_detail::tables();
        for (int sb = 0; sb < 32; ++sb) {
            const float* in = xr + sb * 18;
            const uint8_t bt = (g.window_switching && g.block_type == 2u && g.mixed_block && sb < 2)
                                   ? 0u : g.block_type;
            float raw[36]{};
            if (bt == 2u) {
                for (int w = 0; w < 3; ++w) {
                    for (int n = 0; n < 12; ++n) {
                        float sum = 0.0f;
                        for (int k = 0; k < 6; ++k) sum += in[k * 3 + w] * tbl.cos12[n][k];
                        raw[6 + w * 6 + n] += sum * tbl.win_short[n];
                    }
                }
            } else {
                const float* win = tbl.win[bt & 3u];
                for (int n = 0; n < 36; ++n) {
                    float sum = 0.0f;
                    for (int k = 0; k < 18; ++k) sum += in[k] * tbl.cos36[n][k];
                    raw[n] = sum * win[n];
                }
            }
            for (int i = 0; i < 18; ++i) {
                float v = raw[i] + overlap_[ch][sb][i];
                if ((sb & 1) && (i & 1)) v = -v; // frequency inversion
                sb_out[sb][i] = v;
                overlap_[ch][sb][i] = raw[i + 18];
            }
        }
    }

    void polyphase_synth(uint8_t ch, const float sb_out[32][18], float pcm[576]) {
        const auto& tbl = mp3_detail::tables();
        float* v = synth_v_[ch];
        int off = synth_off_[ch];

        for (int t = 0; t < 18; ++t) {
            off = (off - 64) & 1023;
            for (int i = 0; i < 64; ++i) {
                float sum = 0.0f;
                const float* c = tbl.synth_cos[i];
                for (int k = 0; k < 32; ++k) sum += sb_out[k][t] * c[k];
                v[(off + i) & 1023] = sum;
            }
            float* out = pcm + t * 32;
            for (int k = 0; k < 32; ++k) {
                float sum = 0.0f;
                for (int j = 0; j < 8; ++j) {
                    const int i0 = 64 * j + k;
                    const int i1 = i0 + 32;
                    sum += v[(off + 128 * j + k) & 1023] * tbl.synth_d[i0];
                    sum += v[(off + 128 * j + 96 + k) & 1023] * tbl.synth_d[i1];
                }
                out[k] = sum;
            }
        }
        synth_off_[ch] = off;
    }

    StreamInfo           stream_;
    uint32_t             last_rate_ = 0;
    uint32_t             last_ch_ = 0;
    std::vector<uint8_t> reservoir_;
    std::vector<uint8_t> main_buf_;
    float                overlap_[2][32][18]{};
    float                synth_v_[2][1024]{};
    int                  synth_off_[2]{};
    bool                 seen_audio_ = false;
};

} // namespace media
