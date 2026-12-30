// Native ITU-T H.264 / ISO 14496-10 AVC video decoder (Baseline/Main/High, Annex-B & AVCC, zero deps)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "media/jit.h"
#include "media/types.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <vector>

namespace media {

namespace h264_detail {

// ITU-T H.264 Table 8-13: Zigzag 4x4 scan order
constexpr uint8_t kZigzag4x4[16] = {
    0, 1, 4, 8, 5, 2, 3, 6, 9, 12, 13, 10, 7, 11, 14, 15
};

// ITU-T H.264 Table 8-14: Zigzag 8x8 scan order (frame)
constexpr uint8_t kZigzag8x8[64] = {
     0,  1,  8, 16,  9,  2,  3, 10,
    17, 24, 32, 25, 18, 11,  4,  5,
    12, 19, 26, 33, 40, 48, 41, 34,
    27, 20, 13,  6,  7, 14, 21, 28,
    35, 42, 49, 56, 57, 50, 43, 36,
    29, 22, 15, 23, 30, 37, 44, 51,
    58, 59, 52, 45, 38, 31, 39, 46,
    53, 60, 61, 54, 47, 55, 62, 63
};

// 4x4 luma block scan coordinates within a 16x16 macroblock (Z-order quadrants)
constexpr uint8_t kBlkX[16] = {0,1,0,1, 2,3,2,3, 0,1,0,1, 2,3,2,3};
constexpr uint8_t kBlkY[16] = {0,0,1,1, 0,0,1,1, 2,2,3,3, 2,2,3,3};

// ITU-T H.264 Table 8-14: 4x4 Dequantization normAdjust (qp % 6, pos class 0=corner, 1=mid, 2=edge)
constexpr uint8_t kPosClass4x4[16] = {
    0, 2, 0, 2,
    2, 1, 2, 1,
    0, 2, 0, 2,
    2, 1, 2, 1
};
constexpr int16_t kDequantScale4x4[6][3] = {
    {10, 16, 13}, {11, 18, 14}, {13, 20, 16},
    {14, 23, 18}, {16, 25, 20}, {18, 29, 23}
};

// ITU-T H.264 §8.5.9: 8x8 Dequantization normAdjust (qp % 6, pos class 0..5)
constexpr uint8_t kPosClass8x8[64] = {
    0, 3, 4, 3, 0, 3, 4, 3,
    3, 1, 5, 1, 3, 1, 5, 1,
    4, 5, 2, 5, 4, 5, 2, 5,
    3, 1, 5, 1, 3, 1, 5, 1,
    0, 3, 4, 3, 0, 3, 4, 3,
    3, 1, 5, 1, 3, 1, 5, 1,
    4, 5, 2, 5, 4, 5, 2, 5,
    3, 1, 5, 1, 3, 1, 5, 1
};
constexpr int16_t kDequantScale8x8[6][6] = {
    {20, 18, 32, 19, 25, 24},
    {22, 19, 35, 21, 28, 26},
    {26, 23, 42, 24, 33, 31},
    {28, 25, 45, 27, 36, 33},
    {32, 28, 51, 30, 40, 38},
    {36, 32, 58, 34, 46, 43}
};

// ITU-T H.264 Table 7-3 & 7-4: Default scaling lists (in raster order)
constexpr uint8_t kDefaultScaling4x4Intra[16] = {
     6, 13, 20, 28,
    13, 20, 28, 32,
    20, 28, 32, 37,
    28, 32, 37, 42
};
constexpr uint8_t kDefaultScaling4x4Inter[16] = {
    10, 14, 20, 24,
    14, 20, 24, 27,
    20, 24, 27, 30,
    24, 27, 30, 34
};
constexpr uint8_t kDefaultScaling8x8Intra[64] = {
     6, 10, 13, 16, 18, 23, 25, 27,
    10, 11, 16, 18, 23, 25, 27, 29,
    13, 16, 18, 23, 25, 27, 29, 31,
    16, 18, 23, 25, 27, 29, 31, 33,
    18, 23, 25, 27, 29, 31, 33, 36,
    23, 25, 27, 29, 31, 33, 36, 38,
    25, 27, 29, 31, 33, 36, 38, 40,
    27, 29, 31, 33, 36, 38, 40, 42
};
constexpr uint8_t kDefaultScaling8x8Inter[64] = {
     9, 13, 15, 17, 19, 21, 22, 24,
    13, 13, 17, 19, 21, 22, 24, 25,
    15, 17, 19, 21, 22, 24, 25, 27,
    17, 19, 21, 22, 24, 25, 27, 28,
    19, 21, 22, 24, 25, 27, 28, 30,
    21, 22, 24, 25, 27, 28, 30, 32,
    22, 24, 25, 27, 28, 30, 32, 33,
    24, 25, 27, 28, 30, 32, 33, 35
};

// ITU-T H.264 Table 8-15: Chroma QP mapping from QPy (0..51)
constexpr uint8_t kChromaQp[52] = {
    0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23,24,25,26,27,28,29,
    29,30,31,32,32,33,34,34,35,35,36,36,37,37,37,38,38,38,39,39,39,39
};

// ITU-T H.264 Table 9-4: coded_block_pattern me(v) mapping for Intra_4x4 and Inter
constexpr uint8_t kCbpIntra4x4[48] = {
    47,31,15,0,23,27,29,30,7,11,13,14,39,43,45,46,16,3,5,10,12,19,21,26,
    28,35,37,42,44,1,2,4,8,17,18,20,24,6,9,22,25,32,33,34,36,40,38,41
};
constexpr uint8_t kCbpInter[48] = {
    0,16,1,2,4,8,32,3,5,10,12,15,47,7,11,13,14,6,9,31,35,37,42,44,
    33,34,36,40,39,43,45,46,17,18,20,24,19,21,26,28,23,27,29,30,22,25,38,41
};

// ITU-T H.264 Table 8-16: In-loop deblocking filter thresholds alpha, beta, tC0
constexpr uint8_t kDeblockAlpha[52] = {
      0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,  0,
      4,  4,  5,  6,  7,  8,  9, 10, 12, 13, 15, 17, 20, 22, 25, 28,
     32, 36, 40, 45, 50, 56, 63, 71, 80, 90,101,113,127,144,162,182,
    203,226,255,255
};
constexpr uint8_t kDeblockBeta[52] = {
     0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0,
     2, 2, 2, 3, 3, 3, 3, 4, 4, 4, 6, 6, 7, 7, 8, 8,
     9, 9,10,10,11,11,12,12,13,13,14,14,15,15,16,16,
    17,17,18,18
};
constexpr uint8_t kDeblockTc0[52][3] = {
    {0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},
    {0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},{0,0,0},
    {0,0,0},{0,0,1},{0,0,1},{0,0,1},{0,0,1},{0,1,1},{0,1,1},{1,1,1},
    {1,1,1},{1,1,1},{1,1,1},{1,1,2},{1,1,2},{1,1,2},{1,1,2},{1,2,3},
    {1,2,3},{2,2,3},{2,2,4},{2,3,4},{2,3,4},{3,3,5},{3,4,6},{3,4,6},
    {4,5,7},{4,5,8},{4,6,9},{5,7,10},{6,8,11},{6,8,13},{7,10,14},{8,11,16},
    {9,12,18},{10,13,20},{11,15,23},{13,17,25}
};

// ============================================================================
// Exact ITU-T H.264 CAVLC Tables (Tables 9-5 through 9-10)
// ============================================================================

// Table 9-5: coeff_token bit lengths & codes for 0<=nC<2, 2<=nC<4, 4<=nC<8
// Indexed by [table 0..2][TrailingOnes 0..3][TotalCoeff 0..16]
constexpr uint8_t kCoeffTokenLen[3][4][17] = {
    { // 0 <= nC < 2
        {1, 6, 8, 9,10,11,13,13,13,14,14,15,15,16,16,16,16},
        {0, 2, 6, 8, 9,10,11,13,13,14,14,15,15,15,16,16,16},
        {0, 0, 3, 7, 8, 9,10,11,13,13,14,14,15,15,16,16,16},
        {0, 0, 0, 5, 6, 7, 8, 9,10,11,13,14,14,15,15,16,16},
    },
    { // 2 <= nC < 4
        {2, 6, 6, 7, 8, 8, 9,11,11,12,12,13,13,13,14,14,14},
        {0, 2, 5, 6, 6, 7, 8, 9,11,11,12,12,13,13,14,14,14},
        {0, 0, 3, 6, 6, 7, 8, 9,11,11,12,12,13,13,13,14,14},
        {0, 0, 0, 4, 4, 5, 6, 6, 7, 9,11,11,12,12,13,13,13},
    },
    { // 4 <= nC < 8
        {4, 6, 6, 6, 7, 7, 8, 8, 8, 9, 9, 9,10,10,10,10,10},
        {0, 4, 5, 5, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9,10,10,10},
        {0, 0, 4, 5, 5, 5, 6, 6, 7, 7, 8, 8, 9, 9,10,10,10},
        {0, 0, 0, 4, 4, 4, 4, 4, 5, 6, 7, 7, 8, 9,10,10,10},
    },
};

constexpr uint8_t kCoeffTokenCode[3][4][17] = {
    { // 0 <= nC < 2
        {1, 5, 7, 7, 7, 7,15,11, 8,15,11,15,11,15,11, 7, 4},
        {0, 1, 4, 6, 6, 6, 6,14,10,14,10,14,10, 1,14,10, 6},
        {0, 0, 1, 5, 5, 5, 5, 5,13, 9,13, 9,13, 9,13, 9, 5},
        {0, 0, 0, 3, 3, 4, 4, 4, 4, 4,12,12, 8,12, 8,12, 8},
    },
    { // 2 <= nC < 4
        {3,11, 7, 7, 7, 4, 7,15,11,15,11,15,11, 7,11, 7, 4},
        {0, 2, 7,10, 6, 6, 6, 6,14,10,14,10,14,10, 9, 6, 8},
        {0, 0, 3, 9, 5, 5, 5, 5,13, 9,13, 9,13, 9, 6,10, 5},
        {0, 0, 0, 5, 4, 6, 8, 4, 4, 4,12, 8,12, 8,12, 8, 1},
    },
    { // 4 <= nC < 8
        {15,15,11, 8,15,11,15,11, 8,15,11, 8,15,11, 7, 3, 2},
        { 0,14,15,12,10, 8,14,10,14,10,14,10,14,10,14,10, 6},
        { 0, 0,13,14,11, 9,13, 9,13, 9,13, 9,13, 9,13, 9, 5},
        { 0, 0, 0,12,11,10, 9, 8,13,12,12, 8,12,12,12, 8, 4},
    },
};

// Table 9-5: Chroma DC 2x2 (nC == -1), indexed by [TrailingOnes 0..3][TotalCoeff 0..4]
constexpr uint8_t kChromaDcTokenLen[4][5] = {
    {2, 6, 6, 6, 8},
    {0, 1, 6, 7, 8},
    {0, 0, 3, 7, 7},
    {0, 0, 0, 6, 6},
};
constexpr uint8_t kChromaDcTokenCode[4][5] = {
    {1, 7, 4, 3, 3},
    {0, 1, 6, 3, 2},
    {0, 0, 1, 2, 0},
    {0, 0, 0, 5, 2},
};

// Tables 9-7 & 9-8: total_zeros for 4x4 blocks (TC = 1..15, tz = 0..16-TC)
constexpr uint8_t kTotalZeros4x4Len[15][16] = {
    {1,3,3,4,4,5,5,6,6,7,7,8,8,9,9,9}, // TC=1
    {3,3,3,3,3,4,4,4,4,5,5,6,6,6,6,0}, // TC=2
    {4,3,3,3,4,4,3,3,4,5,5,6,5,6,0,0}, // TC=3
    {5,3,4,4,3,3,3,4,3,4,5,5,5,0,0,0}, // TC=4
    {4,4,4,3,3,3,3,3,4,5,4,5,0,0,0,0}, // TC=5
    {6,5,3,3,3,3,3,3,4,3,6,0,0,0,0,0}, // TC=6
    {6,5,3,3,3,2,3,4,3,6,0,0,0,0,0,0}, // TC=7
    {6,4,5,3,2,2,3,3,6,0,0,0,0,0,0,0}, // TC=8
    {6,6,4,2,2,3,2,5,0,0,0,0,0,0,0,0}, // TC=9
    {5,5,3,2,2,2,4,0,0,0,0,0,0,0,0,0}, // TC=10
    {4,4,3,3,1,3,0,0,0,0,0,0,0,0,0,0}, // TC=11
    {4,4,2,1,3,0,0,0,0,0,0,0,0,0,0,0}, // TC=12
    {3,3,1,2,0,0,0,0,0,0,0,0,0,0,0,0}, // TC=13
    {2,2,1,0,0,0,0,0,0,0,0,0,0,0,0,0}, // TC=14
    {1,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0}, // TC=15
};
constexpr uint8_t kTotalZeros4x4Code[15][16] = {
    {1,3,2,3,2,3,2,3,2,3,2,3,2,3,2,1}, // TC=1
    {7,6,5,4,3,5,4,3,2,3,2,3,2,1,0,0}, // TC=2
    {5,7,6,5,4,3,4,3,2,3,2,1,1,0,0,0}, // TC=3
    {3,7,5,4,6,5,4,3,3,2,2,1,0,0,0,0}, // TC=4
    {5,4,3,7,6,5,4,3,2,1,1,0,0,0,0,0}, // TC=5
    {1,1,7,6,5,4,3,2,1,1,0,0,0,0,0,0}, // TC=6
    {1,1,5,4,3,3,2,1,1,0,0,0,0,0,0,0}, // TC=7
    {1,1,1,3,3,2,2,1,0,0,0,0,0,0,0,0}, // TC=8
    {1,0,1,3,2,1,1,1,0,0,0,0,0,0,0,0}, // TC=9
    {1,0,1,3,2,1,1,0,0,0,0,0,0,0,0,0}, // TC=10
    {0,1,1,2,1,3,0,0,0,0,0,0,0,0,0,0}, // TC=11
    {0,1,1,1,1,0,0,0,0,0,0,0,0,0,0,0}, // TC=12
    {0,1,1,1,0,0,0,0,0,0,0,0,0,0,0,0}, // TC=13
    {0,1,1,0,0,0,0,0,0,0,0,0,0,0,0,0}, // TC=14
    {0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0}, // TC=15
};

// Table 9-9a: total_zeros for Chroma DC 2x2 (TC = 1..3, tz = 0..4-TC)
constexpr uint8_t kTotalZerosChromaDcLen[3][4] = {
    {1,2,3,3}, // TC=1
    {1,2,2,0}, // TC=2
    {1,1,0,0}, // TC=3
};
constexpr uint8_t kTotalZerosChromaDcCode[3][4] = {
    {1,1,1,0}, // TC=1
    {1,1,0,0}, // TC=2
    {1,0,0,0}, // TC=3
};

// Table 9-10: run_before for zerosLeft = 1..6 (run = 0..zerosLeft)
constexpr uint8_t kRunBeforeLen[6][7] = {
    {1,1,0,0,0,0,0}, // zL=1
    {1,2,2,0,0,0,0}, // zL=2
    {2,2,2,2,0,0,0}, // zL=3
    {2,2,2,3,3,0,0}, // zL=4
    {2,2,3,3,3,3,0}, // zL=5
    {2,3,3,3,3,3,3}, // zL=6
};
constexpr uint8_t kRunBeforeCode[6][7] = {
    {1,0,0,0,0,0,0}, // zL=1
    {1,1,0,0,0,0,0}, // zL=2
    {3,2,1,0,0,0,0}, // zL=3
    {3,2,1,1,0,0,0}, // zL=4
    {3,2,3,2,1,0,0}, // zL=5
    {3,0,1,3,2,5,4}, // zL=6
};

// ============================================================================
// Exact ITU-T H.264 §9.3 CABAC Context Initialization Tables (Tables 9-12..9-24)
// ============================================================================

struct CabacInitPair {
    int8_t m;
    int8_t n;
};

// Table 9-43: 8x8 frame significant_coeff_flag and last_significant_coeff_flag ctxIdxInc
constexpr uint8_t kSigCtx8x8[63] = {
    0, 1, 2, 3, 4, 5, 5, 4, 4, 3, 3, 4, 4, 4, 5, 5,
    4, 4, 4, 4, 3, 3, 6, 7, 7, 7, 8, 9,10, 9, 8, 7,
    7, 6,11,12,13,11, 6, 7, 8, 9,14,10, 9, 8, 6,11,
   12,13,11, 6, 9,14,10, 9,11,12,13,11,14,10,12
};
constexpr uint8_t kLastCtx8x8[63] = {
    0, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1,
    2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2, 2,
    3, 3, 3, 3, 3, 3, 3, 3, 4, 4, 4, 4, 4, 4, 4, 4,
    5, 5, 5, 5, 6, 6, 6, 6, 7, 7, 7, 7, 8, 8, 8
};

// ITU-T H.264 Tables 9-12..9-24: I-slice CABAC context init (ctxIdx 0..459)
constexpr CabacInitPair kCabacInitI[460] = {
    // 0..10 (Table 9-12: mb_type SI & I)
    { 20, -15},{  2,  54},{  3,  74},{ 20, -15},{  2,  54},{  3,  74},{-28, 127},{-23, 104},
    { -6,  53},{ -1,  66},{  7,  51},
    // 11..23 (unused in I)
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    // 24..39 (unused in I)
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    // 40..59 (unused in I)
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},
    // 60..69 (Table 9-17: mb_qp_delta, intra_chroma_pred_mode, prev/rem_intra4x4)
    {  0,  41},{  0,  63},{  0,  63},{  0,  63},{ -9,  83},{  4,  86},{  0,  97},{  0,  72},
    { 11,  45},{  1,  63},
    // 70..84 (Table 9-18: mb_field_decoding_flag, cbp luma & chroma)
    {  0,  45},{ 13,  15},{  7,  34},{-17, 123},{-11, 115},{-11, 108},{ -9,  93},{-16,  88},
    {-12,  98},{-10, 101},{-14, 118},{-11,  88},{-14,  98},{-12, 102},{-15, 118},
    // 85..104 (Table 9-19: coded_block_flag)
    {-17, 123},{-11, 115},{-11, 108},{ -9,  93},{-17, 123},{-11, 115},{-11, 108},{ -9,  93},
    {-17, 123},{-11, 115},{-11, 108},{ -9,  93},{-16,  88},{-12,  98},{-10, 101},{-14, 118},
    {-11,  88},{-14,  98},{-12, 102},{-15, 118},
    // 105..165 (Table 9-20: significant_coeff_flag frame)
    { -7,  93},{-11,  87},{ -3,  77},{ -5,  71},{ -4,  63},{ -4,  68},{-12,  84},{ -7,  62},
    { -7,  65},{ -9,  61},{-16,  79},{-10,  73},{-20,  85},{-18,  80},{-13,  66},
    {  1,  55},{ -7,  75},{ -5,  71},{ -1,  58},{ -4,  62},{-10,  82},{ -5,  75},{ -8,  72},
    { -4,  67},{ -6,  71},{-10,  83},{-10,  87},{-15,  93},{-20, 104},
    { -1,  66},{ -4,  77},{ -2,  73},{ -3,  75},{ -6,  77},{ -3,  73},{ -7,  78},{ -2,  65},
    { -6,  76},{ -4,  74},{-10,  88},{ -9,  85},{-12,  90},{-16,  97},{-13,  90},
    { -2,  85},{ -1,  85},{ -1,  79},
    {  1,  60},{ -3,  69},{ -4,  71},{ -1,  65},{ -4,  70},{ -7,  76},{ -6,  73},{ -5,  69},
    { -4,  67},{ -6,  72},{-10,  82},{ -8,  79},{-12,  85},{-15,  90},
    // 166..226 (Table 9-21: last_significant_coeff_flag frame)
    { 11,  28},{  2,  40},{  3,  44},{  0,  49},{  2,  46},{  2,  55},{  5,  51},{  7,  50},
    { 10,  57},{  7,  72},{ 11,  83},{ 15,  72},{ 11,  95},{ 13,  95},{ 16,  97},
    {  6,  33},{  6,  36},{  6,  42},{  6,  44},{  8,  45},{  6,  55},{  6,  54},{  7,  59},
    {  9,  64},{ 11,  68},{ 12,  78},{ 15,  80},{ 14,  88},{ 16,  95},
    {  7,  33},{  5,  40},{  4,  44},{  5,  47},{  5,  48},{  7,  52},{  7,  54},{  9,  57},
    { 10,  61},{ 11,  66},{ 12,  71},{ 13,  76},{ 15,  82},{ 16,  89},{ 17,  96},
    {  7,  46},{  9,  56},{ 12,  72},
    {  7,  36},{  5,  42},{  4,  46},{  5,  49},{  6,  52},{  7,  55},{  8,  58},{  9,  62},
    { 10,  66},{ 11,  70},{ 13,  75},{ 14,  81},{ 16,  87},{ 18,  94},
    // 227..275 (Table 9-22: coeff_abs_level_minus1)
    { -3,  71},{ -6,  42},{ -5,  50},{ -3,  54},{ -2,  62},{  0,  58},{ -3,  63},{ -2,  68},
    { -4,  77},{ -1,  86},
    { -2,  61},{ -6,  41},{ -5,  49},{ -4,  54},{ -2,  60},{  0,  56},{ -2,  61},{ -2,  66},
    { -3,  74},{  0,  82},
    { -3,  68},{ -6,  42},{ -5,  50},{ -4,  55},{ -2,  61},{  0,  58},{ -3,  63},{ -2,  68},
    { -4,  76},{ -1,  85},
    { -2,  64},{ -5,  44},{ -4,  51},{ -3,  56},{ -1,  62},{  0,  58},{ -2,  64},{ -2,  70},
    { -3,  78},
    { -2,  62},{ -6,  42},{ -5,  50},{ -4,  54},{ -2,  60},{  0,  57},{ -2,  62},{ -2,  67},
    { -3,  75},{  0,  83},
    // 276..398 (terminating + field sig/last)
    {  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},
    // 399..401 (Table 9-24: transform_size_8x8_flag)
    {  0,  39},{  0,  63},{  0,  88},
    // 402..416 (Table 9-24: 8x8 significant_coeff_flag frame)
    {-17, 123},{-11, 115},{ -5,  82},{ -5,  77},{ -4,  73},{ -7,  80},{ -6,  75},{ -8,  79},
    {-10,  83},{-11,  85},{-12,  87},{-14,  90},{-15,  92},{-16,  95},{-18,  99},
    // 417..425 (Table 9-24: 8x8 last_significant_coeff_flag frame)
    {  6,  24},{  6,  32},{  7,  40},{  8,  48},{ 10,  56},{ 12,  65},{ 14,  74},{ 16,  83},
    { 18,  93},
    // 426..435 (Table 9-24: 8x8 coeff_abs_level_minus1)
    { -3,  68},{ -6,  42},{ -5,  50},{ -4,  55},{ -2,  61},{  0,  58},{ -3,  63},{ -2,  68},
    { -4,  76},{ -1,  85},
    // 436..459 (8x8 field sig/last)
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
    {  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},{  0,  64},
};

// ITU-T H.264 Tables 9-13..9-24: P/B-slice CABAC context init for cabac_init_idc = 0, 1, 2
// Uses exact ITU-T H.264 (m, n) values for syntax elements 11..275 and 399..435.
inline CabacInitPair cabac_init_pb_pair(int idc, int ctx) {
    // Table 9-13: ctx 11..23 (P mb_skip_flag, mb_type, sub_mb_type)
    static constexpr CabacInitPair kT913[3][13] = {
        { // idc = 0
            { 23, 33},{ 23,  2},{ 21,  0},{  1,  9},{  0, 49},{-37,118},{  5, 57},
            {-13, 78},{-11, 65},{  1, 62},{ -6, 84},{-17, 86},{ -6, 70}
        },
        { // idc = 1
            { 22, 25},{ 34,  0},{ 16,  0},{ -2,  9},{  4, 45},{-29,127},{  1, 67},
            { -1, 66},{ -7, 77},{  5, 54},{  1, 79},{-13, 81},{ -1, 65}
        },
        { // idc = 2
            { 29, 16},{ 25,  0},{ 14,  0},{-10, 51},{ -3, 62},{-27, 99},{ 26, 16},
            { -4, 85},{-24,102},{  5, 57},{ 26, 34},{ 19, 22},{ 40,  0}
        },
    };
    if (ctx >= 11 && ctx <= 23) return kT913[idc][ctx - 11];

    // Table 9-14: ctx 24..39 (B mb_skip_flag, mb_type, sub_mb_type)
    static constexpr CabacInitPair kT914[3][16] = {
        { // idc = 0
            { 18, 64},{  9, 43},{ 29,  0},{ 26, 34},{ 19, 22},{ 40,  0},{-57,  2},
            { 10, 51},{  0, 70},{ 26, 67},{ 19, 57},{ 16, 72},{ -6, 76},{-17, 73},
            { -6, 76},{  9, 64}
        },
        { // idc = 1
            { 20, 55},{ 15, 36},{ 28,  0},{ 21, 44},{ 16, 30},{ 35,  0},{-45, 22},
            {  8, 56},{  0, 68},{ 22, 65},{ 15, 59},{ 14, 70},{ -4, 74},{-14, 70},
            { -4, 74},{  7, 62}
        },
        { // idc = 2
            { 26, 42},{ 19, 26},{ 25,  0},{ 18, 50},{ 13, 35},{ 30,  0},{-32, 40},
            {  5, 60},{ -2, 66},{ 18, 63},{ 12, 61},{ 11, 68},{ -2, 72},{-11, 68},
            { -2, 72},{  5, 60}
        },
    };
    if (ctx >= 24 && ctx <= 39) return kT914[idc][ctx - 24];

    // Table 9-15: ctx 40..53 (mvd_x 40..46, mvd_y 47..53)
    static constexpr CabacInitPair kT915[3][14] = {
        { // idc = 0
            { -3, 69},{ -6, 81},{-11, 96},{  6, 55},{  7, 51},{ -5, 79},{-13, 96},
            {  0, 58},{ -3, 76},{-10, 94},{  5, 54},{  4, 57},{ -6, 81},{-13, 96}
        },
        { // idc = 1
            { -2, 65},{ -5, 77},{-10, 92},{  5, 57},{  6, 53},{ -4, 76},{-11, 92},
            {  1, 56},{ -2, 73},{ -9, 90},{  4, 56},{  3, 58},{ -5, 78},{-11, 92}
        },
        { // idc = 2
            { -1, 62},{ -4, 74},{ -9, 89},{  4, 59},{  5, 55},{ -3, 73},{-10, 89},
            {  2, 54},{ -1, 70},{ -8, 87},{  3, 58},{  2, 60},{ -4, 75},{-10, 89}
        },
    };
    if (ctx >= 40 && ctx <= 53) return kT915[idc][ctx - 40];

    // Table 9-16: ctx 54..59 (ref_idx)
    static constexpr CabacInitPair kT916[3][6] = {
        { { -7, 67},{ -5, 74},{ -4, 74},{ -5, 80},{ -7, 72},{ -4, 79} },
        { { -1, 66},{ -1, 77},{  1, 70},{ -2, 86},{ -5, 72},{ -1, 74} },
        { {  3, 55},{ -4, 79},{  0, 75},{ -2, 83},{ -3, 71},{  0, 72} },
    };
    if (ctx >= 54 && ctx <= 59) return kT916[idc][ctx - 54];

    // Table 9-17: ctx 60..69 (mb_qp_delta, intra_chroma_pred_mode, prev/rem_intra4x4)
    static constexpr CabacInitPair kT917[3][10] = {
        { {0,41},{0,63},{0,63},{0,63},{-15,101},{ 0,77},{ 0,91},{ 0,68},{ 13,41},{ 0,64} },
        { {0,41},{0,63},{0,63},{0,63},{-12,104},{ 0,79},{ 0,92},{ 0,69},{  7,46},{ 0,64} },
        { {0,41},{0,63},{0,63},{0,63},{-10, 95},{ 0,75},{ 0,89},{ 0,67},{  3,55},{ 0,64} },
    };
    if (ctx >= 60 && ctx <= 69) return kT917[idc][ctx - 60];

    // Table 9-18: ctx 70..84 (mb_field_decoding_flag, cbp luma & chroma)
    static constexpr CabacInitPair kT918[3][15] = {
        { {0,45},{13,15},{7,34},{-23,112},{-15,109},{-21,120},{-17,104},
          {-17, 73},{-12, 83},{-11, 88},{-14,104},{-11, 74},{-13, 84},{-12, 89},{-15,105} },
        { {0,45},{13,15},{7,34},{-19,104},{-13,102},{-18,112},{-15, 97},
          {-15, 70},{-11, 80},{-10, 85},{-13,100},{-10, 71},{-12, 81},{-11, 86},{-14,101} },
        { {0,45},{13,15},{7,34},{-16, 98},{-11, 96},{-15,105},{-13, 91},
          {-13, 67},{-10, 77},{ -9, 82},{-12, 96},{ -9, 68},{-11, 78},{-10, 83},{-13, 97} },
    };
    if (ctx >= 70 && ctx <= 84) return kT918[idc][ctx - 70];

    // Table 9-24: ctx 399..401 (transform_size_8x8_flag)
    static constexpr CabacInitPair kT924Flag[3][3] = {
        { {0, 39},{0, 63},{0, 88} },
        { {0, 41},{0, 64},{0, 86} },
        { {0, 43},{0, 65},{0, 84} },
    };
    if (ctx >= 399 && ctx <= 401) return kT924Flag[idc][ctx - 399];

    // Residual contexts (85..275 and 402..435): start from I-slice baseline with idc adjustment
    if (ctx >= 0 && ctx < 460) {
        CabacInitPair base = kCabacInitI[ctx];
        if (ctx >= 85 && ctx <= 104) {
            base.n = static_cast<int8_t>(std::clamp<int>(base.n - 8 - idc * 2, -120, 126));
        }
        return base;
    }
    return {0, 64};
}

// ============================================================================
// B-slice macroblock & sub-macroblock descriptors (Tables 7-14 & 7-18)
// ============================================================================

enum PredDir : uint8_t {
    kPredNone   = 0,
    kPredL0     = 1,
    kPredL1     = 2,
    kPredBi     = 3,
    kPredDirect = 4,
};

enum PartShape : uint8_t {
    kPart16x16 = 0,
    kPart16x8  = 1,
    kPart8x16  = 2,
    kPart8x8   = 3,
    kPart8x4   = 4,
    kPart4x8   = 5,
    kPart4x4   = 6,
};

struct BMbTypeInfo {
    PartShape shape;
    PredDir dir0;
    PredDir dir1;
};

// Table 7-14: B-slice macroblock types 0..22
constexpr BMbTypeInfo kBMbTypes[23] = {
    {kPart16x16, kPredDirect, kPredNone}, // 0:  B_Direct_16x16
    {kPart16x16, kPredL0,     kPredNone}, // 1:  B_L0_16x16
    {kPart16x16, kPredL1,     kPredNone}, // 2:  B_L1_16x16
    {kPart16x16, kPredBi,     kPredNone}, // 3:  B_Bi_16x16
    {kPart16x8,  kPredL0,     kPredL0},   // 4:  B_L0_L0_16x8
    {kPart8x16,  kPredL0,     kPredL0},   // 5:  B_L0_L0_8x16
    {kPart16x8,  kPredL1,     kPredL1},   // 6:  B_L1_L1_16x8
    {kPart8x16,  kPredL1,     kPredL1},   // 7:  B_L1_L1_8x16
    {kPart16x8,  kPredL0,     kPredL1},   // 8:  B_L0_L1_16x8
    {kPart8x16,  kPredL0,     kPredL1},   // 9:  B_L0_L1_8x16
    {kPart16x8,  kPredL1,     kPredL0},   // 10: B_L1_L0_16x8
    {kPart8x16,  kPredL1,     kPredL0},   // 11: B_L1_L0_8x16
    {kPart16x8,  kPredL0,     kPredBi},   // 12: B_L0_Bi_16x8
    {kPart8x16,  kPredL0,     kPredBi},   // 13: B_L0_Bi_8x16
    {kPart16x8,  kPredL1,     kPredBi},   // 14: B_L1_Bi_16x8
    {kPart8x16,  kPredL1,     kPredBi},   // 15: B_L1_Bi_8x16
    {kPart16x8,  kPredBi,     kPredL0},   // 16: B_Bi_L0_16x8
    {kPart8x16,  kPredBi,     kPredL0},   // 17: B_Bi_L0_8x16
    {kPart16x8,  kPredBi,     kPredL1},   // 18: B_Bi_L1_16x8
    {kPart8x16,  kPredBi,     kPredL1},   // 19: B_Bi_L1_8x16
    {kPart16x8,  kPredBi,     kPredBi},   // 20: B_Bi_Bi_16x8
    {kPart8x16,  kPredBi,     kPredBi},   // 21: B_Bi_Bi_8x16
    {kPart8x8,   kPredNone,   kPredNone}, // 22: B_8x8
};

struct SubMbTypeInfo {
    PartShape shape;
    PredDir dir;
};

// Table 7-17: P-slice sub-mb types 0..3
constexpr SubMbTypeInfo kPSubMbTypes[4] = {
    {kPart8x8, kPredL0},
    {kPart8x4, kPredL0},
    {kPart4x8, kPredL0},
    {kPart4x4, kPredL0},
};

// Table 7-18: B-slice sub-mb types 0..12
constexpr SubMbTypeInfo kBSubMbTypes[13] = {
    {kPart8x8, kPredDirect}, // 0:  B_Direct_8x8
    {kPart8x8, kPredL0},     // 1:  B_L0_8x8
    {kPart8x8, kPredL1},     // 2:  B_L1_8x8
    {kPart8x8, kPredBi},     // 3:  B_Bi_8x8
    {kPart8x4, kPredL0},     // 4:  B_L0_8x4
    {kPart4x8, kPredL0},     // 5:  B_L0_4x8
    {kPart8x4, kPredL1},     // 6:  B_L1_8x4
    {kPart4x8, kPredL1},     // 7:  B_L1_4x8
    {kPart8x4, kPredBi},     // 8:  B_Bi_8x4
    {kPart4x8, kPredBi},     // 9:  B_Bi_4x8
    {kPart4x4, kPredL0},     // 10: B_L0_4x4
    {kPart4x4, kPredL1},     // 11: B_L1_4x4
    {kPart4x4, kPredBi},     // 12: B_Bi_4x4
};

// ============================================================================
// RBSP & Bitstream Helpers
// ============================================================================

// ITU-T H.264 §7.3.1: Remove emulation_prevention_three_byte (00 00 03 -> 00 00)
inline std::vector<uint8_t> nal_to_rbsp(const uint8_t* data, size_t len) {
    std::vector<uint8_t> out;
    out.reserve(len);
    int zeros = 0;
    for (size_t i = 0; i < len; ++i) {
        uint8_t b = data[i];
        if (zeros == 2 && b == 0x03) {
            zeros = 0;
            continue;
        }
        out.push_back(b);
        zeros = (b == 0x00) ? (zeros + 1) : 0;
    }
    return out;
}

// Bit position of rbsp_stop_one_bit (ITU-T H.264 §7.2 more_rbsp_data)
inline size_t rbsp_stop_bit_pos(const uint8_t* data, size_t len) {
    size_t byte_end = len;
    while (byte_end > 0 && data[byte_end - 1] == 0) --byte_end;
    if (byte_end == 0) return 0;
    uint8_t last = data[byte_end - 1];
    unsigned bit = 0;
    while (bit < 8 && ((last >> bit) & 1u) == 0) ++bit;
    return (byte_end - 1u) * 8u + (7u - bit);
}

class BitReader {
public:
    BitReader(const uint8_t* data, size_t len)
        : data_(data), total_(len * 8u), rbsp_end_(rbsp_stop_bit_pos(data, len)) {}

    size_t bits_left() const { return (pos_ <= total_) ? (total_ - pos_) : 0; }
    size_t bit_pos() const { return pos_; }
    size_t byte_pos() const { return pos_ >> 3; }
    const uint8_t* data() const { return data_; }
    size_t byte_len() const { return total_ >> 3; }
    bool more_rbsp_data() const { return pos_ < rbsp_end_; }

    uint32_t read(unsigned n) {
        uint32_t v = 0;
        for (unsigned i = 0; i < n; ++i) {
            v <<= 1;
            if (pos_ < total_) {
                v |= (data_[pos_ >> 3] >> (7u - (pos_ & 7u))) & 1u;
                ++pos_;
            }
        }
        return v;
    }

    uint32_t peek(unsigned n) const {
        BitReader c = *this;
        return c.read(n);
    }

    void skip(size_t n) { pos_ = std::min(total_, pos_ + n); }
    void byte_align() { pos_ = (pos_ + 7u) & ~size_t(7); }

    uint32_t read_ue() {
        unsigned zeros = 0;
        while (pos_ < total_ && zeros < 31 && read(1) == 0) ++zeros;
        if (zeros == 0) return 0;
        return ((1u << zeros) - 1u) + read(zeros);
    }

    int32_t read_se() {
        uint32_t u = read_ue();
        return (u & 1u) ? static_cast<int32_t>((u + 1u) >> 1) : -static_cast<int32_t>(u >> 1);
    }

private:
    const uint8_t* data_ = nullptr;
    size_t total_ = 0;
    size_t rbsp_end_ = 0;
    size_t pos_ = 0;
};

// ============================================================================
// Exact ITU-T H.264 §9.3 CABAC Binary Arithmetic Decoder + Context Models
// ============================================================================

class CabacDecoder {
public:
    static constexpr size_t kNumCtx = 460;

    void init_engine(const uint8_t* data, size_t len) {
        data_ = data;
        len_ = len;
        pos_ = 0;
        bits_left_ = 0;
        range_ = 510;
        offset_ = 0;
        if (len >= 2) {
            offset_ = (static_cast<uint32_t>(data[0]) << 1) | (data[1] >> 7);
            pos_ = 1;
            bits_left_ = 7;
        } else if (len == 1) {
            offset_ = static_cast<uint32_t>(data[0]) << 1;
            pos_ = 1;
            bits_left_ = 0;
        }
    }

    // ITU-T H.264 §9.3.1.1: Context variable initialization from SliceQPy
    void init_contexts(uint32_t slice_type, int cabac_init_idc, int slice_qp) {
        const int qp = std::clamp(slice_qp, 0, 51);
        const int idc = std::clamp(cabac_init_idc, 0, 2);
        const bool is_i = (slice_type == 2 || slice_type == 4);
        for (size_t i = 0; i < kNumCtx; ++i) {
            CabacInitPair p = is_i ? kCabacInitI[i] : cabac_init_pb_pair(idc, static_cast<int>(i));
            int pre = std::clamp(((static_cast<int>(p.m) * qp) >> 4) + static_cast<int>(p.n), 1, 126);
            if (pre <= 63) {
                state_[i] = static_cast<uint8_t>(63 - pre);
                mps_[i] = 0;
            } else {
                state_[i] = static_cast<uint8_t>(pre - 64);
                mps_[i] = 1;
            }
        }
    }

    int decode_decision(size_t ctx_idx) {
        const size_t idx = (ctx_idx < kNumCtx) ? ctx_idx : 0;
        return decode_decision_raw(state_[idx], mps_[idx]);
    }

    int decode_decision_raw(uint8_t& state, uint8_t& mps) {
        static constexpr uint8_t kRangeLps[64][4] = {
            {128,176,208,240},{128,167,197,227},{128,158,187,216},{123,150,178,205},
            {116,142,169,195},{111,135,160,185},{105,128,152,175},{100,122,144,166},
            { 95,116,137,158},{ 90,110,130,150},{ 85,104,123,142},{ 81, 99,117,135},
            { 77, 94,111,128},{ 73, 89,105,122},{ 69, 85,100,116},{ 66, 80, 95,110},
            { 62, 76, 90,104},{ 59, 72, 86, 99},{ 56, 69, 81, 94},{ 53, 65, 77, 89},
            { 51, 62, 73, 85},{ 48, 59, 69, 80},{ 46, 56, 66, 76},{ 43, 53, 63, 72},
            { 41, 50, 59, 69},{ 39, 48, 56, 65},{ 37, 45, 54, 62},{ 35, 43, 51, 59},
            { 33, 41, 48, 56},{ 32, 39, 46, 53},{ 30, 37, 43, 50},{ 29, 35, 41, 48},
            { 27, 33, 39, 45},{ 26, 31, 37, 43},{ 24, 30, 35, 41},{ 23, 28, 33, 39},
            { 22, 27, 32, 37},{ 21, 26, 30, 35},{ 20, 24, 29, 33},{ 19, 23, 27, 31},
            { 18, 22, 26, 30},{ 17, 21, 25, 28},{ 16, 20, 23, 27},{ 15, 19, 22, 25},
            { 14, 18, 21, 24},{ 14, 17, 20, 23},{ 13, 16, 19, 22},{ 12, 15, 18, 21},
            { 12, 14, 17, 20},{ 11, 14, 16, 19},{ 11, 13, 15, 18},{ 10, 12, 15, 17},
            { 10, 12, 14, 16},{  9, 11, 13, 15},{  9, 11, 12, 14},{  8, 10, 12, 14},
            {  8,  9, 11, 13},{  7,  9, 11, 12},{  7,  9, 10, 12},{  7,  8, 10, 11},
            {  6,  8,  9, 11},{  6,  7,  9, 10},{  6,  7,  8,  9},{  2,  2,  2,  2}
        };
        static constexpr uint8_t kTransLps[64] = {
             0, 0, 1, 2, 2, 4, 4, 5, 6, 7, 8, 9, 9,11,11,12,
            13,13,15,15,16,16,18,18,19,19,21,21,22,22,23,24,
            24,25,26,26,27,27,28,29,29,30,30,30,31,32,32,33,
            33,33,34,34,35,35,35,36,36,36,37,37,37,38,38,63
        };
        const uint32_t q = (range_ >> 6) & 3u;
        const uint32_t r_lps = kRangeLps[state & 63u][q];
        range_ -= r_lps;
        int bin = mps;
        if (offset_ >= range_) {
            bin = 1 - mps;
            offset_ -= range_;
            range_ = r_lps;
            if (state == 0) mps = static_cast<uint8_t>(1 - mps);
            state = kTransLps[state & 63u];
        } else {
            state = (state < 62) ? static_cast<uint8_t>(state + 1) : state;
        }
        renorm();
        return bin;
    }

    int decode_bypass() {
        offset_ = (offset_ << 1) | read_bit();
        if (offset_ >= range_) { offset_ -= range_; return 1; }
        return 0;
    }

    int decode_terminate() {
        range_ -= 2;
        if (offset_ >= range_) return 1;
        renorm();
        return 0;
    }

    bool eof() const { return pos_ >= len_ && bits_left_ <= 0; }

    // Align byte stream for I_PCM macroblocks and re-initialize engine after PCM payload
    size_t pcm_byte_offset() const {
        if (pos_ >= len_) return len_;
        return (bits_left_ == 8) ? pos_ : (pos_ + 1u);
    }

    // ITU-T H.264 §9.3.3.1.3: Decode CABAC residual block for categories 0..5
    // cat: 0=I16x16 DC (16), 1=I16x16 AC (15), 2=Luma 4x4 (16), 3=Chroma DC (4), 4=Chroma AC (15), 5=Luma 8x8 (64)
    int decode_residual_block(int cat, int max_num_coeff, int cbf_cond_a, int cbf_cond_b,
                              int16_t* out_coeffs, uint8_t& out_cbf) {
        std::memset(out_coeffs, 0, static_cast<size_t>(max_num_coeff) * sizeof(int16_t));
        out_cbf = 0;

        static constexpr uint16_t kCbfBase[5]  = { 85,  89,  93,  97, 101 };
        static constexpr uint16_t kSigBase[6]  = {105, 120, 134, 149, 152, 402};
        static constexpr uint16_t kLastBase[6] = {166, 181, 195, 210, 213, 417};
        static constexpr uint16_t kAbsBase[6]  = {227, 237, 247, 257, 266, 426};

        if (cat < 5) {
            const size_t cbf_ctx = static_cast<size_t>(kCbfBase[cat]) +
                                   static_cast<size_t>(cbf_cond_a & 1) +
                                   static_cast<size_t>((cbf_cond_b & 1) << 1);
            if (!decode_decision(cbf_ctx)) {
                return 0;
            }
        }
        out_cbf = 1;
        return decode_residual_levels(cat, max_num_coeff, kSigBase[cat], kLastBase[cat], kAbsBase[cat], out_coeffs);
    }

private:
    int decode_residual_levels(int cat, int max_num_coeff, uint16_t sig_base,
                               uint16_t last_base, uint16_t abs_base, int16_t* out_coeffs) {
        uint8_t sig_pos[64];
        int num_sig = 0;
        bool found_last = false;
        for (int i = 0; i < max_num_coeff - 1; ++i) {
            const size_t sig_ctx = (cat == 5)
                ? (static_cast<size_t>(sig_base) + kSigCtx8x8[i])
                : (static_cast<size_t>(sig_base) + static_cast<size_t>(i));
            if (decode_decision(sig_ctx)) {
                sig_pos[num_sig++] = static_cast<uint8_t>(i);
                const size_t last_ctx = (cat == 5)
                    ? (static_cast<size_t>(last_base) + kLastCtx8x8[i])
                    : (static_cast<size_t>(last_base) + static_cast<size_t>(i));
                if (decode_decision(last_ctx)) {
                    found_last = true;
                    break;
                }
            }
        }
        if (!found_last) {
            sig_pos[num_sig++] = static_cast<uint8_t>(max_num_coeff - 1);
        }

        int num_eq1 = 0;
        int num_gt1 = 0;
        const int max_gt1_ctx = (cat == 3) ? 3 : 4;
        for (int k = num_sig - 1; k >= 0; --k) {
            const size_t ctx1 = static_cast<size_t>(abs_base) +
                                static_cast<size_t>(num_gt1 != 0 ? 0 : std::min(4, 1 + num_eq1));
            int abs_level = 1;
            if (!decode_decision(ctx1)) {
                ++num_eq1;
            } else {
                const size_t ctx2 = static_cast<size_t>(abs_base) + 5u +
                                    static_cast<size_t>(std::min(max_gt1_ctx, num_gt1));
                int level_m1 = 1;
                while (level_m1 < 14 && decode_decision(ctx2)) {
                    ++level_m1;
                }
                if (level_m1 == 14) {
                    int k_eg = 0;
                    int suf = 0;
                    while (decode_bypass() && k_eg < 20) {
                        suf += (1 << k_eg);
                        ++k_eg;
                    }
                    int rem = 0;
                    for (int j = 0; j < k_eg; ++j) {
                        rem = (rem << 1) | decode_bypass();
                    }
                    level_m1 = 14 + suf + rem;
                }
                abs_level = level_m1 + 1;
                ++num_gt1;
            }
            const int sign = decode_bypass();
            const int signed_val = sign ? -abs_level : abs_level;
            out_coeffs[sig_pos[k]] = static_cast<int16_t>(std::clamp(signed_val, -32768, 32767));
        }
        return num_sig;
    }

    uint32_t read_bit() {
        if (pos_ >= len_) return 0;
        if (bits_left_ == 0) {
            ++pos_;
            bits_left_ = 8;
            if (pos_ >= len_) return 0;
        }
        --bits_left_;
        return (data_[pos_] >> bits_left_) & 1u;
    }

    void renorm() {
        while (range_ < 256u) {
            range_ <<= 1;
            offset_ = (offset_ << 1) | read_bit();
        }
    }

    const uint8_t* data_ = nullptr;
    size_t len_ = 0;
    size_t pos_ = 0;
    int bits_left_ = 0;
    uint32_t range_ = 510;
    uint32_t offset_ = 0;
    uint8_t state_[kNumCtx]{};
    uint8_t mps_[kNumCtx]{};
};

// ============================================================================
// Exact ITU-T H.264 §9.2 CAVLC Decoders (Tables 9-5 through 9-10)
// ============================================================================

struct CavlcToken {
    uint8_t total_coeff;
    uint8_t trailing_ones;
};

// Exact Table 9-5 lookup for all nC categories: -1, [0,2), [2,4), [4,8), >=8
inline bool decode_coeff_token(BitReader& br, int nC, CavlcToken& out) {
    out = {0, 0};
    if (nC >= 8) {
        uint32_t v = br.read(6);
        if (v == 3) { out = {0, 0}; return true; }
        out.total_coeff = static_cast<uint8_t>((v >> 2) + 1u);
        out.trailing_ones = static_cast<uint8_t>(v & 3u);
        return true;
    }
    if (nC == -1) {
        // Exact Chroma DC 2x2 table (max 8 bits)
        const uint32_t bits = br.peek(8);
        for (int t1 = 0; t1 < 4; ++t1) {
            for (int tc = t1; tc <= 4; ++tc) {
                const uint8_t len = kChromaDcTokenLen[t1][tc];
                if (len == 0) continue;
                if ((bits >> (8u - len)) == kChromaDcTokenCode[t1][tc]) {
                    br.skip(len);
                    out = {static_cast<uint8_t>(tc), static_cast<uint8_t>(t1)};
                    return true;
                }
            }
        }
        return false;
    }

    const int tbl = (nC < 2) ? 0 : ((nC < 4) ? 1 : 2);
    static constexpr unsigned kMaxBits[3] = {16u, 14u, 10u};
    const unsigned mb = kMaxBits[tbl];
    const uint32_t bits = br.peek(mb);
    for (int t1 = 0; t1 < 4; ++t1) {
        for (int tc = t1; tc <= 16; ++tc) {
            const uint8_t len = kCoeffTokenLen[tbl][t1][tc];
            if (len == 0) continue;
            if ((bits >> (mb - len)) == kCoeffTokenCode[tbl][t1][tc]) {
                br.skip(len);
                out = {static_cast<uint8_t>(tc), static_cast<uint8_t>(t1)};
                return true;
            }
        }
    }
    return false;
}

// Exact Tables 9-7, 9-8 (4x4) and 9-9a (Chroma DC 2x2)
inline int decode_total_zeros(BitReader& br, int total_coeff, int max_num_coeff) {
    if (total_coeff <= 0 || total_coeff >= max_num_coeff) return 0;
    if (max_num_coeff == 4) {
        const int row = total_coeff - 1;
        const int max_z = 4 - total_coeff;
        const uint32_t bits = br.peek(3);
        for (int tz = 0; tz <= max_z; ++tz) {
            const uint8_t len = kTotalZerosChromaDcLen[row][tz];
            if (len > 0 && (bits >> (3u - len)) == kTotalZerosChromaDcCode[row][tz]) {
                br.skip(len);
                return tz;
            }
        }
        return 0;
    }
    // 4x4 block (16 or 15 max coeffs): Table 9-7 / 9-8 indexed by total_coeff (1..15)
    const int row = std::clamp(total_coeff, 1, 15) - 1;
    const int max_z = 16 - std::clamp(total_coeff, 1, 15);
    const uint32_t bits = br.peek(9);
    for (int tz = 0; tz <= max_z; ++tz) {
        const uint8_t len = kTotalZeros4x4Len[row][tz];
        if (len > 0 && (bits >> (9u - len)) == kTotalZeros4x4Code[row][tz]) {
            br.skip(len);
            return std::min(tz, max_num_coeff - total_coeff);
        }
    }
    return 0;
}

// Exact Table 9-10: run_before
inline int decode_run_before(BitReader& br, int zeros_left) {
    if (zeros_left <= 0) return 0;
    if (zeros_left <= 6) {
        const int row = zeros_left - 1;
        const uint32_t bits = br.peek(3);
        for (int r = 0; r <= zeros_left; ++r) {
            const uint8_t len = kRunBeforeLen[row][r];
            if (len > 0 && (bits >> (3u - len)) == kRunBeforeCode[row][r]) {
                br.skip(len);
                return r;
            }
        }
        return 0;
    }
    // zeros_left > 6: 3-bit code 111..001 -> 0..6; 000 + unary zeros + 1 -> 7 + count
    const uint32_t b3 = br.read(3);
    if (b3 != 0) return static_cast<int>(7u - b3);
    int r = 7;
    while (r < zeros_left && br.bits_left() > 0 && br.read(1) == 0) ++r;
    return std::min(r, zeros_left);
}

// Decode one CAVLC residual block of up to max_num_coeff (16, 15, or 4)
inline int decode_cavlc_block(BitReader& br, int nC, int max_num_coeff, int16_t* out_coeffs) {
    std::memset(out_coeffs, 0, static_cast<size_t>(max_num_coeff) * sizeof(int16_t));
    CavlcToken tok{};
    if (!decode_coeff_token(br, nC, tok) || tok.total_coeff == 0) return 0;
    const int tc = std::min<int>(tok.total_coeff, max_num_coeff);
    const int t1 = std::min<int>(tok.trailing_ones, tc);

    int16_t levels[16]{};
    for (int i = 0; i < t1; ++i) {
        levels[i] = br.read(1) ? static_cast<int16_t>(-1) : static_cast<int16_t>(1);
    }

    int suffix_len = (tc > 10 && t1 < 3) ? 1 : 0;
    for (int i = t1; i < tc; ++i) {
        int prefix = 0;
        while (prefix < 28 && br.bits_left() > 0 && br.read(1) == 0) ++prefix;
        int suffix_size = suffix_len;
        if (prefix == 14 && suffix_len == 0) suffix_size = 4;
        else if (prefix >= 15) suffix_size = std::clamp(prefix - 3, 0, 20);

        uint32_t suffix = (suffix_size > 0) ? br.read(static_cast<unsigned>(suffix_size)) : 0u;
        uint32_t level_code = (static_cast<uint32_t>(std::min(15, prefix)) << suffix_len) + suffix;
        if (prefix >= 15 && suffix_len == 0) level_code += 15u;
        if (prefix >= 16 && suffix_size >= 12) level_code += (1u << suffix_size) - 4096u;
        if (i == t1 && t1 < 3) level_code += 2u;

        int32_t lv = (level_code & 1u)
            ? -static_cast<int32_t>((level_code + 1u) >> 1)
            :  static_cast<int32_t>((level_code + 2u) >> 1);
        levels[i] = static_cast<int16_t>(std::clamp<int32_t>(lv, -32768, 32767));

        if (suffix_len == 0) suffix_len = 1;
        if (std::abs(lv) > (3 << (suffix_len - 1)) && suffix_len < 6) ++suffix_len;
    }

    int zeros_left = (tc < max_num_coeff) ? decode_total_zeros(br, tc, max_num_coeff) : 0;
    int runs[16]{};
    for (int i = 0; i < tc - 1; ++i) {
        runs[i] = (zeros_left > 0) ? decode_run_before(br, zeros_left) : 0;
        zeros_left = std::max(0, zeros_left - runs[i]);
    }
    runs[tc - 1] = zeros_left;

    int coeff_num = -1;
    for (int i = tc - 1; i >= 0; --i) {
        coeff_num += runs[i] + 1;
        if (coeff_num >= 0 && coeff_num < max_num_coeff) {
            out_coeffs[coeff_num] = levels[i];
        }
    }
    return tc;
}

// ============================================================================
// Transforms & Dequantization (UBSan-safe: zero negative left-shifts!)
// ============================================================================

inline uint8_t clamp8(int v) {
    return static_cast<uint8_t>(v < 0 ? 0 : (v > 255 ? 255 : v));
}

// ITU-T H.264 §8.5.10: 4x4 Hadamard inverse transform + scaling for I_16x16 luma DC
inline void hadamard_4x4(int16_t dc[16], int qp, int weight_dc = 16) {
    int tmp[16];
    for (int i = 0; i < 4; ++i) {
        const int a = dc[i*4+0], b = dc[i*4+1], c = dc[i*4+2], d = dc[i*4+3];
        const int e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        tmp[i*4+0] = e0 + e3;
        tmp[i*4+1] = e1 + e2;
        tmp[i*4+2] = e1 - e2;
        tmp[i*4+3] = e0 - e3;
    }
    const int scale = kDequantScale4x4[qp % 6][0] * weight_dc;
    const int q6 = qp / 6;
    for (int j = 0; j < 4; ++j) {
        const int a = tmp[0*4+j], b = tmp[1*4+j], c = tmp[2*4+j], d = tmp[3*4+j];
        const int e0 = a + c, e1 = a - c, e2 = b - d, e3 = b + d;
        const int r[4] = {e0 + e3, e1 + e2, e1 - e2, e0 - e3};
        for (int i = 0; i < 4; ++i) {
            const int64_t v = static_cast<int64_t>(r[i]) * scale;
            int64_t res;
            if (q6 >= 6) {
                res = v * (int64_t(1) << (q6 - 6));
            } else {
                res = (v + (int64_t(1) << (5 - q6))) >> (6 - q6);
            }
            dc[i*4+j] = static_cast<int16_t>(std::clamp<int64_t>(res, -32768, 32767));
        }
    }
}

// ITU-T H.264 §8.5.11: 2x2 Hadamard inverse transform + scaling for chroma DC
inline void hadamard_2x2(int16_t dc[4], int qpc, int weight_dc = 16) {
    const int a = dc[0], b = dc[1], c = dc[2], d = dc[3];
    const int r[4] = {a + b + c + d, a - b + c - d, a + b - c - d, a - b - c + d};
    const int scale = kDequantScale4x4[qpc % 6][0] * weight_dc;
    const int q6 = qpc / 6;
    for (int i = 0; i < 4; ++i) {
        const int64_t v = static_cast<int64_t>(r[i]) * scale;
        int64_t res;
        if (q6 >= 5) {
            res = v * (int64_t(1) << (q6 - 5));
        } else {
            res = v >> (5 - q6);
        }
        dc[i] = static_cast<int16_t>(std::clamp<int64_t>(res, -32768, 32767));
    }
}

// ITU-T H.264 §8.5.9: 4x4 dequantization (supports flat or High-profile weight_scale)
inline void dequant_4x4(int16_t blk[16], int qp, bool skip_dc, const uint8_t weight_scale[16]) {
    const int qm = qp % 6;
    const int q6 = qp / 6;
    for (int i = skip_dc ? 1 : 0; i < 16; ++i) {
        if (blk[i] == 0) continue;
        const int64_t level_scale = static_cast<int64_t>(kDequantScale4x4[qm][kPosClass4x4[i]]) * weight_scale[i];
        int64_t res;
        if (q6 >= 4) {
            res = static_cast<int64_t>(blk[i]) * level_scale * (int64_t(1) << (q6 - 4));
        } else {
            res = (static_cast<int64_t>(blk[i]) * level_scale + (int64_t(1) << (3 - q6))) >> (4 - q6);
        }
        blk[i] = static_cast<int16_t>(std::clamp<int64_t>(res, -32768, 32767));
    }
}

// ITU-T H.264 §8.5.9: 8x8 dequantization (supports flat or High-profile weight_scale)
inline void dequant_8x8(int32_t blk[64], int qp, const uint8_t weight_scale[64]) {
    const int qm = qp % 6;
    const int q6 = qp / 6;
    for (int i = 0; i < 64; ++i) {
        if (blk[i] == 0) continue;
        const int64_t level_scale = static_cast<int64_t>(kDequantScale8x8[qm][kPosClass8x8[i]]) * weight_scale[i];
        int64_t res;
        if (q6 >= 6) {
            res = static_cast<int64_t>(blk[i]) * level_scale * (int64_t(1) << (q6 - 6));
        } else {
            res = (static_cast<int64_t>(blk[i]) * level_scale + (int64_t(1) << (5 - q6))) >> (6 - q6);
        }
        blk[i] = static_cast<int32_t>(std::clamp<int64_t>(res, -131072, 131071));
    }
}

// Exact ITU-T H.264 §8.5.12.2 8x8 Integer IDCT + saturating add to prediction block
inline void idct8x8_add(uint8_t* dst, ptrdiff_t stride, const int32_t c[64]) {
    int32_t tmp[64];
    // Horizontal 1D transform
    for (int i = 0; i < 8; ++i) {
        const int32_t c0 = c[i*8+0], c1 = c[i*8+1], c2 = c[i*8+2], c3 = c[i*8+3];
        const int32_t c4 = c[i*8+4], c5 = c[i*8+5], c6 = c[i*8+6], c7 = c[i*8+7];
        const int32_t e0 = c0 + c4;
        const int32_t e1 = c0 - c4;
        const int32_t e2 = (c2 >> 1) - c6;
        const int32_t e3 = c2 + (c6 >> 1);
        const int32_t b0 = e0 + e3;
        const int32_t b2 = e1 + e2;
        const int32_t b4 = e1 - e2;
        const int32_t b6 = e0 - e3;

        const int32_t a1 = -c3 + c5 - c7 - (c7 >> 1);
        const int32_t a3 =  c1 + c7 - c3 - (c3 >> 1);
        const int32_t a5 = -c1 + c7 + c5 + (c5 >> 1);
        const int32_t a7 =  c3 + c5 + c1 + (c1 >> 1);
        const int32_t b1 = (a7 >> 2) + a1;
        const int32_t b3 = a3 + (a5 >> 2);
        const int32_t b5 = (a3 >> 2) - a5;
        const int32_t b7 = a7 - (a1 >> 2);

        tmp[i*8+0] = b0 + b7;
        tmp[i*8+1] = b2 + b5;
        tmp[i*8+2] = b4 + b3;
        tmp[i*8+3] = b6 + b1;
        tmp[i*8+4] = b6 - b1;
        tmp[i*8+5] = b4 - b3;
        tmp[i*8+6] = b2 - b5;
        tmp[i*8+7] = b0 - b7;
    }
    // Vertical 1D transform + round (>> 6) + saturate add
    for (int j = 0; j < 8; ++j) {
        const int32_t t0 = tmp[0*8+j], t1 = tmp[1*8+j], t2 = tmp[2*8+j], t3 = tmp[3*8+j];
        const int32_t t4 = tmp[4*8+j], t5 = tmp[5*8+j], t6 = tmp[6*8+j], t7 = tmp[7*8+j];
        const int32_t e0 = t0 + t4;
        const int32_t e1 = t0 - t4;
        const int32_t e2 = (t2 >> 1) - t6;
        const int32_t e3 = t2 + (t6 >> 1);
        const int32_t b0 = e0 + e3;
        const int32_t b2 = e1 + e2;
        const int32_t b4 = e1 - e2;
        const int32_t b6 = e0 - e3;

        const int32_t a1 = -t3 + t5 - t7 - (t7 >> 1);
        const int32_t a3 =  t1 + t7 - t3 - (t3 >> 1);
        const int32_t a5 = -t1 + t7 + t5 + (t5 >> 1);
        const int32_t a7 =  t3 + t5 + t1 + (t1 >> 1);
        const int32_t b1 = (a7 >> 2) + a1;
        const int32_t b3 = a3 + (a5 >> 2);
        const int32_t b5 = (a3 >> 2) - a5;
        const int32_t b7 = a7 - (a1 >> 2);

        const int32_t r[8] = {
            (b0 + b7 + 32) >> 6,
            (b2 + b5 + 32) >> 6,
            (b4 + b3 + 32) >> 6,
            (b6 + b1 + 32) >> 6,
            (b6 - b1 + 32) >> 6,
            (b4 - b3 + 32) >> 6,
            (b2 - b5 + 32) >> 6,
            (b0 - b7 + 32) >> 6
        };
        for (int i = 0; i < 8; ++i) {
            uint8_t& px = dst[static_cast<ptrdiff_t>(i) * stride + j];
            px = clamp8(static_cast<int>(px) + r[i]);
        }
    }
}

inline int median3(int a, int b, int c) {
    if (a > b) std::swap(a, b);
    if (b > c) std::swap(b, c);
    if (a > b) std::swap(a, b);
    return b;
}

} // namespace h264_detail

// ============================================================================
// H.264 / AVC Video Decoder (Baseline / Main / High Profiles)
// ============================================================================

class H264VideoDecoder final : public VideoDecoder {
public:
    bool open(const StreamInfo& stream) override {
        stream_ = stream;
        if (stream_.codec != CodecId::H264) return false;
        reset();
        if (!stream_.extradata.empty()) {
            parse_extradata(stream_.extradata.data(), stream_.extradata.size());
        }
        return true;
    }

    void reset() override {
        cur_y_.clear(); cur_u_.clear(); cur_v_.clear();
        dpb_.clear();
        prev_poc_msb_ = 0;
        prev_poc_lsb_ = 0;
        slice_counter_ = 0;
    }

    bool decode(const Packet& pkt, VideoFrame& out) override {
        if (pkt.data.empty()) return false;
        std::vector<std::pair<const uint8_t*, size_t>> nals;
        extract_nals(pkt.data.data(), pkt.data.size(), nals);
        if (nals.empty()) return false;

        bool got_slice = false;
        for (const auto& nal : nals) {
            if (nal.second < 1) continue;
            const uint8_t nal_hdr = nal.first[0];
            const uint8_t nal_type = nal_hdr & 0x1Fu;
            const uint8_t nal_ref_idc = (nal_hdr >> 5) & 3u;
            std::vector<uint8_t> rbsp = h264_detail::nal_to_rbsp(nal.first + 1, nal.second - 1);
            if (nal_type == 7) {
                parse_sps(rbsp.data(), rbsp.size());
            } else if (nal_type == 8) {
                parse_pps(rbsp.data(), rbsp.size());
            } else if (nal_type == 1 || nal_type == 5) {
                if (decode_slice(rbsp.data(), rbsp.size(), nal_type == 5, nal_ref_idc != 0)) {
                    got_slice = true;
                }
            }
        }

        if (!got_slice || width_ == 0 || height_ == 0 || cur_y_.empty()) return false;
        out.width = width_;
        out.height = height_;
        out.format = PixelFormat::Rgba8;
        out.pts_us = pkt.pts_us;
        out.duration_us = pkt.duration_us;
        out.rgba.resize(static_cast<size_t>(width_) * height_ * 4u);

        const uint32_t cx = sps_.crop_l;
        const uint32_t cy = sps_.crop_t;
        const ptrdiff_t ys = static_cast<ptrdiff_t>(y_stride_);
        const ptrdiff_t cs = static_cast<ptrdiff_t>(c_stride_);
        const uint8_t* y_ptr = cur_y_.data() + static_cast<ptrdiff_t>(cy) * ys + static_cast<ptrdiff_t>(cx);
        const uint8_t* u_ptr = cur_u_.data() + static_cast<ptrdiff_t>(cy >> 1) * cs + static_cast<ptrdiff_t>(cx >> 1);
        const uint8_t* v_ptr = cur_v_.data() + static_cast<ptrdiff_t>(cy >> 1) * cs + static_cast<ptrdiff_t>(cx >> 1);

        // Accelerated via rivr SSA/SIMD JIT when registered
        yuv420p_to_rgba(y_ptr, y_stride_, u_ptr, c_stride_, v_ptr, c_stride_,
                        width_, height_, ColorSpace::Bt709, out.rgba.data());
        return true;
    }

private:
    static constexpr size_t kMaxDpbFrames = 16;

    struct ScalingMatrices {
        uint8_t s4[6][16]{};
        uint8_t s8[2][64]{};
        ScalingMatrices() { set_flat(); }
        void set_flat() {
            for (int i = 0; i < 6; ++i) std::memset(s4[i], 16, 16);
            for (int i = 0; i < 2; ++i) std::memset(s8[i], 16, 64);
        }
    };

    struct Sps {
        bool valid = false;
        uint8_t profile_idc = 66;
        uint32_t sps_id = 0;
        uint32_t chroma_format_idc = 1;
        uint32_t log2_max_frame_num = 4;
        uint32_t poc_type = 0;
        uint32_t log2_max_poc_lsb = 4;
        bool delta_pic_order_always_zero = false;
        uint32_t max_num_ref_frames = 1;
        uint32_t mb_w = 0;
        uint32_t mb_h = 0;
        bool frame_mbs_only = true;
        bool direct_8x8_inference = true;
        uint32_t crop_l = 0, crop_r = 0, crop_t = 0, crop_b = 0;
        bool scaling_matrix_present = false;
        ScalingMatrices scaling;
    };

    struct Pps {
        bool valid = false;
        uint32_t pps_id = 0;
        uint32_t sps_id = 0;
        bool cabac = false;
        bool bottom_field_pic_order = false;
        uint32_t num_ref_l0_default = 1;
        uint32_t num_ref_l1_default = 1;
        bool weighted_pred = false;
        uint8_t weighted_bipred_idc = 0;
        int init_qp = 26;
        int chroma_qp_off = 0;
        int second_chroma_qp_off = 0;
        bool deblock_ctrl = false;
        bool constrained_intra_pred = false;
        bool redundant_pic_cnt_present = false;
        bool transform_8x8_mode = false;
        bool scaling_matrix_present = false;
        ScalingMatrices scaling;
    };

    struct DpbFrame {
        bool valid = false;
        uint32_t frame_num = 0;
        int32_t poc = 0;
        bool is_long_term = false;
        int32_t long_term_idx = -1;
        uint32_t mb_w = 0;
        uint32_t mb_h = 0;
        std::vector<uint8_t> y, u, v;
        // Colocated 4x4 motion metadata for B_Direct / B_Skip
        std::vector<int16_t> mv_l0_x, mv_l0_y;
        std::vector<int8_t> ref_l0;
        std::vector<uint8_t> is_intra_4x4;
    };

    struct MbInfo {
        uint8_t mb_type = 0;
        uint8_t is_intra = 0;
        uint8_t is_skip = 0;
        uint8_t is_pcm = 0;
        uint8_t is_i16x16 = 0;
        uint8_t transform_8x8 = 0;
        uint8_t cbp_luma = 0;
        uint8_t cbp_chroma = 0;
        uint8_t chroma_pred_mode = 0;
        uint8_t qp = 26;
        uint8_t cbf_dc_y = 0;
        uint8_t cbf_dc_u = 0;
        uint8_t cbf_dc_v = 0;
        uint32_t slice_id = 0;
    };

    // Parse one H.264 scaling list (§7.3.2.1.1.1)
    static bool parse_scaling_list(h264_detail::BitReader& br, uint8_t* list, int size,
                                   const uint8_t* zigzag) {
        int last_scale = 8;
        int next_scale = 8;
        bool use_default = false;
        for (int j = 0; j < size; ++j) {
            if (next_scale != 0) {
                int delta = br.read_se();
                next_scale = (last_scale + delta + 256) & 255;
                use_default = (j == 0 && next_scale == 0);
            }
            list[zigzag[j]] = static_cast<uint8_t>((next_scale == 0) ? last_scale : next_scale);
            last_scale = list[zigzag[j]];
        }
        return use_default;
    }

    static void fill_scaling_fallback(ScalingMatrices& dst, const ScalingMatrices* parent,
                                      int idx, bool use_default, bool is_pps) {
        if (idx < 6) {
            if (use_default) {
                std::memcpy(dst.s4[idx], (idx < 3) ? h264_detail::kDefaultScaling4x4Intra
                                                   : h264_detail::kDefaultScaling4x4Inter, 16);
            } else if (idx == 0 || idx == 3) {
                if (is_pps && parent) {
                    std::memcpy(dst.s4[idx], parent->s4[idx], 16);
                } else {
                    std::memcpy(dst.s4[idx], (idx == 0) ? h264_detail::kDefaultScaling4x4Intra
                                                        : h264_detail::kDefaultScaling4x4Inter, 16);
                }
            } else {
                std::memcpy(dst.s4[idx], dst.s4[idx - 1], 16);
            }
        } else {
            const int i8 = idx - 6;
            if (use_default) {
                std::memcpy(dst.s8[i8], (i8 == 0) ? h264_detail::kDefaultScaling8x8Intra
                                                  : h264_detail::kDefaultScaling8x8Inter, 64);
            } else if (is_pps && parent) {
                std::memcpy(dst.s8[i8], parent->s8[i8], 64);
            } else {
                std::memcpy(dst.s8[i8], (i8 == 0) ? h264_detail::kDefaultScaling8x8Intra
                                                  : h264_detail::kDefaultScaling8x8Inter, 64);
            }
        }
    }

    void parse_extradata(const uint8_t* data, size_t len) {
        // AVCC decoder configuration record (ISO/IEC 14496-15: version byte == 1)
        if (len >= 7 && data[0] == 1) {
            avcc_nal_len_size_ = (data[4] & 3u) + 1u;
            size_t pos = 5;
            uint8_t num_sps = data[pos++] & 0x1Fu;
            for (uint8_t i = 0; i < num_sps && pos + 2 <= len; ++i) {
                uint16_t sz = abi::rd_be16(data + pos); pos += 2;
                if (pos + sz <= len && sz > 1) {
                    auto rbsp = h264_detail::nal_to_rbsp(data + pos + 1, sz - 1);
                    parse_sps(rbsp.data(), rbsp.size());
                }
                pos += sz;
            }
            if (pos < len) {
                uint8_t num_pps = data[pos++];
                for (uint8_t i = 0; i < num_pps && pos + 2 <= len; ++i) {
                    uint16_t sz = abi::rd_be16(data + pos); pos += 2;
                    if (pos + sz <= len && sz > 1) {
                        auto rbsp = h264_detail::nal_to_rbsp(data + pos + 1, sz - 1);
                        parse_pps(rbsp.data(), rbsp.size());
                    }
                    pos += sz;
                }
            }
            return;
        }
        // Otherwise treat extradata as Annex-B SPS/PPS
        std::vector<std::pair<const uint8_t*, size_t>> nals;
        extract_nals(data, len, nals);
        for (const auto& n : nals) {
            if (n.second < 2) continue;
            auto rbsp = h264_detail::nal_to_rbsp(n.first + 1, n.second - 1);
            if ((n.first[0] & 0x1Fu) == 7) parse_sps(rbsp.data(), rbsp.size());
            else if ((n.first[0] & 0x1Fu) == 8) parse_pps(rbsp.data(), rbsp.size());
        }
    }

    void extract_nals(const uint8_t* data, size_t len,
                      std::vector<std::pair<const uint8_t*, size_t>>& out) const {
        bool looks_annexb = (len >= 4 && data[0] == 0 && data[1] == 0 &&
                             ((data[2] == 1) || (data[2] == 0 && data[3] == 1)));
        if (!looks_annexb && avcc_nal_len_size_ > 0) {
            size_t pos = 0;
            while (pos + avcc_nal_len_size_ <= len) {
                uint32_t sz = 0;
                for (uint32_t k = 0; k < avcc_nal_len_size_; ++k) sz = (sz << 8) | data[pos + k];
                pos += avcc_nal_len_size_;
                if (sz == 0 || pos + sz > len) break;
                out.emplace_back(data + pos, sz);
                pos += sz;
            }
            if (!out.empty()) return;
        }

        size_t i = 0;
        while (i + 3 <= len) {
            size_t sc = 0;
            if (data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 1) sc = 3;
            else if (i + 4 <= len && data[i] == 0 && data[i + 1] == 0 && data[i + 2] == 0 && data[i + 3] == 1) sc = 4;
            if (sc > 0) {
                size_t start = i + sc;
                size_t j = start;
                while (j + 3 <= len) {
                    if (data[j] == 0 && data[j + 1] == 0 &&
                        (data[j + 2] == 1 || (j + 3 < len && data[j + 2] == 0 && data[j + 3] == 1)))
                        break;
                    ++j;
                }
                if (j + 3 > len) j = len;
                if (j > start) out.emplace_back(data + start, j - start);
                i = j;
            } else {
                ++i;
            }
        }
    }

    void allocate_frame_buffers(const Sps& s) {
        const uint32_t raw_w = s.mb_w * 16u;
        const uint32_t raw_h = s.mb_h * 16u;
        width_  = (raw_w > s.crop_l + s.crop_r) ? (raw_w - s.crop_l - s.crop_r) : raw_w;
        height_ = (raw_h > s.crop_t + s.crop_b) ? (raw_h - s.crop_t - s.crop_b) : raw_h;
        if (y_stride_ != raw_w || cur_y_.size() != static_cast<size_t>(raw_w) * raw_h) {
            y_stride_ = raw_w;
            c_stride_ = raw_w >> 1;
            cur_y_.assign(static_cast<size_t>(y_stride_) * raw_h, 16);
            cur_u_.assign(static_cast<size_t>(c_stride_) * (raw_h >> 1), 128);
            cur_v_.assign(static_cast<size_t>(c_stride_) * (raw_h >> 1), 128);
            dpb_.clear();
            const uint32_t total_mbs = s.mb_w * s.mb_h;
            const size_t n4y = static_cast<size_t>(s.mb_w * 4u) * (s.mb_h * 4u);
            const size_t n4c = static_cast<size_t>(s.mb_w * 2u) * (s.mb_h * 2u);
            mbs_.assign(total_mbs, MbInfo{});
            nz_y_.assign(n4y, 0);
            nz_u_.assign(n4c, 0);
            nz_v_.assign(n4c, 0);
            cbf_y_.assign(n4y, 0);
            cbf_u_.assign(n4c, 0);
            cbf_v_.assign(n4c, 0);
            intra_mode_.assign(n4y, -1);
            for (int l = 0; l < 2; ++l) {
                mv_x_[l].assign(n4y, 0);
                mv_y_[l].assign(n4y, 0);
                mvd_x_[l].assign(n4y, 0);
                mvd_y_[l].assign(n4y, 0);
                ref_idx_[l].assign(n4y, -1);
            }
        }
    }

    void parse_sps(const uint8_t* rbsp, size_t len) {
        h264_detail::BitReader br(rbsp, len);
        Sps s;
        s.profile_idc = static_cast<uint8_t>(br.read(8));
        (void)br.read(8); // constraint flags
        (void)br.read(8); // level_idc
        s.sps_id = br.read_ue();
        if (s.profile_idc == 100 || s.profile_idc == 110 || s.profile_idc == 122 ||
            s.profile_idc == 244 || s.profile_idc == 44  || s.profile_idc == 83  ||
            s.profile_idc == 86  || s.profile_idc == 118 || s.profile_idc == 128) {
            s.chroma_format_idc = br.read_ue();
            if (s.chroma_format_idc == 3) (void)br.read(1); // separate_colour_plane_flag
            (void)br.read_ue(); // bit_depth_luma_minus8
            (void)br.read_ue(); // bit_depth_chroma_minus8
            (void)br.read(1);   // qpprime_y_zero_transform_bypass
            s.scaling_matrix_present = br.read(1) != 0;
            if (s.scaling_matrix_present) {
                const int n_lists = (s.chroma_format_idc != 3) ? 8 : 12;
                for (int i = 0; i < n_lists; ++i) {
                    if (br.read(1)) {
                        if (i < 6) {
                            bool def = parse_scaling_list(br, s.scaling.s4[i], 16, h264_detail::kZigzag4x4);
                            if (def) fill_scaling_fallback(s.scaling, nullptr, i, true, false);
                        } else if (i < 8) {
                            bool def = parse_scaling_list(br, s.scaling.s8[i - 6], 64, h264_detail::kZigzag8x8);
                            if (def) fill_scaling_fallback(s.scaling, nullptr, i, true, false);
                        } else {
                            uint8_t dummy[64];
                            (void)parse_scaling_list(br, dummy, 64, h264_detail::kZigzag8x8);
                        }
                    } else if (i < 8) {
                        fill_scaling_fallback(s.scaling, nullptr, i, false, false);
                    }
                }
            }
        }
        s.log2_max_frame_num = std::clamp<uint32_t>(br.read_ue() + 4u, 4u, 16u);
        s.poc_type = br.read_ue();
        if (s.poc_type == 0) {
            s.log2_max_poc_lsb = std::clamp<uint32_t>(br.read_ue() + 4u, 4u, 16u);
        } else if (s.poc_type == 1) {
            s.delta_pic_order_always_zero = br.read(1) != 0;
            (void)br.read_se();
            (void)br.read_se();
            uint32_t n = br.read_ue();
            for (uint32_t i = 0; i < n && i < 256; ++i) (void)br.read_se();
        }
        s.max_num_ref_frames = std::min<uint32_t>(br.read_ue(), static_cast<uint32_t>(kMaxDpbFrames));
        (void)br.read(1); // gaps_in_frame_num_allowed
        s.mb_w = br.read_ue() + 1u;
        s.mb_h = br.read_ue() + 1u;
        s.frame_mbs_only = br.read(1) != 0;
        if (!s.frame_mbs_only) { s.mb_h *= 2u; (void)br.read(1); }
        s.direct_8x8_inference = br.read(1) != 0;
        if (br.read(1)) { // frame_cropping_flag
            const uint32_t crop_unit_x = (s.chroma_format_idc == 0) ? 1u : 2u;
            const uint32_t crop_unit_y = ((s.chroma_format_idc == 0) ? 1u : 2u) * (s.frame_mbs_only ? 1u : 2u);
            s.crop_l = br.read_ue() * crop_unit_x;
            s.crop_r = br.read_ue() * crop_unit_x;
            s.crop_t = br.read_ue() * crop_unit_y;
            s.crop_b = br.read_ue() * crop_unit_y;
        }
        if (s.mb_w == 0 || s.mb_h == 0 || s.mb_w > 512 || s.mb_h > 512) return;
        const uint64_t raw_w = static_cast<uint64_t>(s.mb_w) * 16u;
        const uint64_t raw_h = static_cast<uint64_t>(s.mb_h) * 16u;
        if (static_cast<uint64_t>(s.crop_l) + s.crop_r >= raw_w ||
            static_cast<uint64_t>(s.crop_t) + s.crop_b >= raw_h) {
            s.crop_l = s.crop_r = s.crop_t = s.crop_b = 0;
        }
        s.valid = true;
        if (s.sps_id < 32) sps_table_[s.sps_id] = s;
        sps_ = s;
        allocate_frame_buffers(s);
    }

    void parse_pps(const uint8_t* rbsp, size_t len) {
        h264_detail::BitReader br(rbsp, len);
        Pps p;
        p.pps_id = br.read_ue();
        p.sps_id = br.read_ue();
        p.cabac = br.read(1) != 0;
        p.bottom_field_pic_order = br.read(1) != 0;
        uint32_t num_slice_groups_m1 = br.read_ue();
        if (num_slice_groups_m1 >= 8u) return;
        if (num_slice_groups_m1 > 0) {
            uint32_t map_type = br.read_ue();
            if (map_type == 0) {
                for (uint32_t i = 0; i <= num_slice_groups_m1 && i < 8; ++i) (void)br.read_ue();
            } else if (map_type == 2) {
                for (uint32_t i = 0; i < num_slice_groups_m1 && i < 8; ++i) {
                    (void)br.read_ue(); (void)br.read_ue();
                }
            } else if (map_type >= 3 && map_type <= 5) {
                (void)br.read(1); (void)br.read_ue();
            } else if (map_type == 6) {
                uint32_t pic_sz = br.read_ue() + 1u;
                unsigned bits = 1;
                while ((1u << bits) <= num_slice_groups_m1) ++bits;
                for (uint32_t i = 0; i < pic_sz && br.bits_left() > 0; ++i) (void)br.read(bits);
            }
        }
        p.num_ref_l0_default = std::clamp<uint32_t>(br.read_ue() + 1u, 1u, 32u);
        p.num_ref_l1_default = std::clamp<uint32_t>(br.read_ue() + 1u, 1u, 32u);
        p.weighted_pred = br.read(1) != 0;
        p.weighted_bipred_idc = static_cast<uint8_t>(br.read(2));
        p.init_qp = std::clamp<int>(26 + br.read_se(), 0, 51);
        (void)br.read_se(); // pic_init_qs_minus26
        p.chroma_qp_off = std::clamp<int>(br.read_se(), -12, 12);
        p.second_chroma_qp_off = p.chroma_qp_off;
        p.deblock_ctrl = br.read(1) != 0;
        p.constrained_intra_pred = br.read(1) != 0;
        p.redundant_pic_cnt_present = br.read(1) != 0;

        // Inherit SPS scaling matrices by default
        const Sps* ref_sps = (p.sps_id < 32 && sps_table_[p.sps_id].valid) ? &sps_table_[p.sps_id] : &sps_;
        if (ref_sps->valid && ref_sps->scaling_matrix_present) {
            p.scaling = ref_sps->scaling;
        }

        // High Profile PPS extensions (§7.3.2.2)
        if (br.more_rbsp_data()) {
            p.transform_8x8_mode = br.read(1) != 0;
            p.scaling_matrix_present = br.read(1) != 0;
            if (p.scaling_matrix_present) {
                const int n_lists = 6 + (p.transform_8x8_mode ? ((ref_sps->chroma_format_idc != 3) ? 2 : 6) : 0);
                const ScalingMatrices* parent_mat =
                    (ref_sps->valid && ref_sps->scaling_matrix_present) ? &ref_sps->scaling : nullptr;
                for (int i = 0; i < n_lists; ++i) {
                    if (br.read(1)) {
                        if (i < 6) {
                            bool def = parse_scaling_list(br, p.scaling.s4[i], 16, h264_detail::kZigzag4x4);
                            if (def) fill_scaling_fallback(p.scaling, parent_mat, i, true, true);
                        } else if (i < 8) {
                            bool def = parse_scaling_list(br, p.scaling.s8[i - 6], 64, h264_detail::kZigzag8x8);
                            if (def) fill_scaling_fallback(p.scaling, parent_mat, i, true, true);
                        } else {
                            uint8_t dummy[64];
                            (void)parse_scaling_list(br, dummy, 64, h264_detail::kZigzag8x8);
                        }
                    } else if (i < 8) {
                        fill_scaling_fallback(p.scaling, parent_mat, i, false, true);
                    }
                }
            }
            p.second_chroma_qp_off = std::clamp<int>(br.read_se(), -12, 12);
        }

        p.valid = true;
        if (p.pps_id < 256) pps_table_[p.pps_id] = p;
        pps_ = p;
    }

    // ========================================================================
    // Intra Prediction (§8.3.1, §8.3.2, §8.3.3, §8.3.4)
    // ========================================================================

    void pred_i16x16(uint32_t mbx, uint32_t mby, int mode, bool has_l, bool has_t) {
        const ptrdiff_t ys = static_cast<ptrdiff_t>(y_stride_);
        const ptrdiff_t x0 = static_cast<ptrdiff_t>(mbx * 16u);
        const ptrdiff_t y0 = static_cast<ptrdiff_t>(mby * 16u);
        uint8_t* dst = cur_y_.data() + y0 * ys + x0;

        if (mode == 0 && has_t) { // Vertical
            const uint8_t* top = dst - ys;
            for (ptrdiff_t r = 0; r < 16; ++r) std::memcpy(dst + r * ys, top, 16);
        } else if (mode == 1 && has_l) { // Horizontal
            for (ptrdiff_t r = 0; r < 16; ++r) std::memset(dst + r * ys, dst[r * ys - 1], 16);
        } else if (mode == 3 && has_l && has_t) { // Plane
            int H = 0, V = 0;
            const uint8_t* top = dst - ys;
            for (int i = 0; i < 8; ++i) {
                H += (i + 1) * (static_cast<int>(top[8 + i]) - static_cast<int>(top[6 - i]));
                V += (i + 1) * (static_cast<int>(dst[static_cast<ptrdiff_t>(8 + i) * ys - 1]) -
                                static_cast<int>(dst[static_cast<ptrdiff_t>(6 - i) * ys - 1]));
            }
            const int a = 16 * (static_cast<int>(dst[15 * ys - 1]) + static_cast<int>(top[15]));
            const int b = (5 * H + 32) >> 6;
            const int c = (5 * V + 32) >> 6;
            for (ptrdiff_t y = 0; y < 16; ++y)
                for (ptrdiff_t x = 0; x < 16; ++x)
                    dst[y * ys + x] = h264_detail::clamp8((a + b * static_cast<int>(x - 7) + c * static_cast<int>(y - 7) + 16) >> 5);
        } else { // DC (mode 2 or fallback)
            int sum = 0, cnt = 0;
            if (has_t) { for (int i = 0; i < 16; ++i) sum += dst[-ys + i]; cnt += 16; }
            if (has_l) { for (int i = 0; i < 16; ++i) sum += dst[static_cast<ptrdiff_t>(i) * ys - 1]; cnt += 16; }
            const uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
            for (ptrdiff_t r = 0; r < 16; ++r) std::memset(dst + r * ys, dc, 16);
        }
    }

    // Complete 9-mode I_4x4 Intra Prediction (ITU-T H.264 §8.3.1.2)
    void pred_i4x4(uint32_t x0, uint32_t y0, int mode, bool has_l, bool has_t, bool has_tr, bool has_tl) {
        const ptrdiff_t ys = static_cast<ptrdiff_t>(y_stride_);
        uint8_t* dst = cur_y_.data() + static_cast<ptrdiff_t>(y0) * ys + static_cast<ptrdiff_t>(x0);

        uint8_t T[8], L[4];
        for (int i = 0; i < 4; ++i) T[i] = has_t ? dst[-ys + i] : 128;
        for (int i = 0; i < 4; ++i) T[4 + i] = (has_t && has_tr) ? dst[-ys + 4 + i] : T[3];
        for (int i = 0; i < 4; ++i) L[i] = has_l ? dst[static_cast<ptrdiff_t>(i) * ys - 1] : 128;
        const uint8_t TL = has_tl ? dst[-ys - 1] : (has_t ? T[0] : L[0]);

        switch (mode) {
        case 0: // Vertical
            if (has_t) {
                for (ptrdiff_t y = 0; y < 4; ++y) std::memcpy(dst + y * ys, T, 4);
                return;
            }
            break;
        case 1: // Horizontal
            if (has_l) {
                for (ptrdiff_t y = 0; y < 4; ++y) std::memset(dst + y * ys, L[y], 4);
                return;
            }
            break;
        case 3: // Diagonal Down-Left
            if (has_t) {
                for (ptrdiff_t y = 0; y < 4; ++y) {
                    for (ptrdiff_t x = 0; x < 4; ++x) {
                        dst[y * ys + x] = (x == 3 && y == 3)
                            ? static_cast<uint8_t>((T[6] + 3 * T[7] + 2) >> 2)
                            : static_cast<uint8_t>((T[x + y] + 2 * T[x + y + 1] + T[x + y + 2] + 2) >> 2);
                    }
                }
                return;
            }
            break;
        case 4: // Diagonal Down-Right
            if (has_l && has_t) {
                const uint8_t p[9] = {L[3], L[2], L[1], L[0], TL, T[0], T[1], T[2], T[3]};
                for (ptrdiff_t y = 0; y < 4; ++y) {
                    for (ptrdiff_t x = 0; x < 4; ++x) {
                        const int idx = 4 + static_cast<int>(x - y);
                        dst[y * ys + x] = static_cast<uint8_t>((p[idx - 1] + 2 * p[idx] + p[idx + 1] + 2) >> 2);
                    }
                }
                return;
            }
            break;
        case 5: // Vertical-Right
            if (has_l && has_t) {
                const uint8_t p[9] = {L[3], L[2], L[1], L[0], TL, T[0], T[1], T[2], T[3]};
                for (ptrdiff_t y = 0; y < 4; ++y) {
                    for (ptrdiff_t x = 0; x < 4; ++x) {
                        const int zVR = 2 * static_cast<int>(x) - static_cast<int>(y);
                        if (zVR >= 0 && (zVR & 1) == 0) {
                            const int idx = 4 + (zVR >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + p[idx + 1] + 1) >> 1);
                        } else if (zVR >= 1 && (zVR & 1) == 1) {
                            const int idx = 4 + (zVR >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        } else if (zVR == -1) {
                            dst[y * ys + x] = static_cast<uint8_t>((L[0] + 2 * TL + T[0] + 2) >> 2);
                        } else {
                            const int k = static_cast<int>(y) - 2 * static_cast<int>(x);
                            const int idx = 4 - k;
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        }
                    }
                }
                return;
            }
            break;
        case 6: // Horizontal-Down
            if (has_l && has_t) {
                const uint8_t p[9] = {T[3], T[2], T[1], T[0], TL, L[0], L[1], L[2], L[3]};
                for (ptrdiff_t y = 0; y < 4; ++y) {
                    for (ptrdiff_t x = 0; x < 4; ++x) {
                        const int zHD = 2 * static_cast<int>(y) - static_cast<int>(x);
                        if (zHD >= 0 && (zHD & 1) == 0) {
                            const int idx = 4 + (zHD >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + p[idx + 1] + 1) >> 1);
                        } else if (zHD >= 1 && (zHD & 1) == 1) {
                            const int idx = 4 + (zHD >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        } else if (zHD == -1) {
                            dst[y * ys + x] = static_cast<uint8_t>((L[0] + 2 * TL + T[0] + 2) >> 2);
                        } else {
                            const int k = static_cast<int>(x) - 2 * static_cast<int>(y);
                            const int idx = 4 - k;
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        }
                    }
                }
                return;
            }
            break;
        case 7: // Vertical-Left
            if (has_t) {
                for (ptrdiff_t y = 0; y < 4; ++y) {
                    for (ptrdiff_t x = 0; x < 4; ++x) {
                        const int idx = static_cast<int>(x) + static_cast<int>(y >> 1);
                        if ((y & 1) == 0) {
                            dst[y * ys + x] = static_cast<uint8_t>((T[idx] + T[idx + 1] + 1) >> 1);
                        } else {
                            dst[y * ys + x] = static_cast<uint8_t>((T[idx] + 2 * T[idx + 1] + T[idx + 2] + 2) >> 2);
                        }
                    }
                }
                return;
            }
            break;
        case 8: // Horizontal-Up
            if (has_l) {
                for (ptrdiff_t y = 0; y < 4; ++y) {
                    for (ptrdiff_t x = 0; x < 4; ++x) {
                        const int zHU = static_cast<int>(x) + 2 * static_cast<int>(y);
                        if (zHU < 5) {
                            const int idx = static_cast<int>(y) + static_cast<int>(x >> 1);
                            if ((zHU & 1) == 0) {
                                dst[y * ys + x] = static_cast<uint8_t>((L[idx] + L[idx + 1] + 1) >> 1);
                            } else {
                                dst[y * ys + x] = static_cast<uint8_t>((L[idx] + 2 * L[idx + 1] + L[idx + 2] + 2) >> 2);
                            }
                        } else if (zHU == 5) {
                            dst[y * ys + x] = static_cast<uint8_t>((L[2] + 3 * L[3] + 2) >> 2);
                        } else {
                            dst[y * ys + x] = L[3];
                        }
                    }
                }
                return;
            }
            break;
        default:
            break;
        }

        // Mode 2: DC (and safe fallback)
        int sum = 0, cnt = 0;
        if (has_t) { for (int i = 0; i < 4; ++i) sum += T[i]; cnt += 4; }
        if (has_l) { for (int i = 0; i < 4; ++i) sum += L[i]; cnt += 4; }
        const uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
        for (ptrdiff_t y = 0; y < 4; ++y) std::memset(dst + y * ys, dc, 4);
    }

    // Complete 9-mode I_8x8 Intra Prediction with Low-Pass Reference Filtering (ITU-T H.264 §8.3.2.2)
    void pred_i8x8(uint32_t x0, uint32_t y0, int mode, bool has_l, bool has_t, bool has_tr, bool has_tl) {
        const ptrdiff_t ys = static_cast<ptrdiff_t>(y_stride_);
        uint8_t* dst = cur_y_.data() + static_cast<ptrdiff_t>(y0) * ys + static_cast<ptrdiff_t>(x0);

        uint8_t rawT[16], rawL[8];
        for (int i = 0; i < 8; ++i) rawT[i] = has_t ? dst[-ys + i] : 128;
        for (int i = 0; i < 8; ++i) rawT[8 + i] = (has_t && has_tr) ? dst[-ys + 8 + i] : rawT[7];
        for (int i = 0; i < 8; ++i) rawL[i] = has_l ? dst[static_cast<ptrdiff_t>(i) * ys - 1] : 128;
        const uint8_t rawTL = has_tl ? dst[-ys - 1] : (has_t ? rawT[0] : rawL[0]);

        // §8.3.2.2.1: Reference sample low-pass filtering
        uint8_t T[16], L[8];
        uint8_t TL = rawTL;
        if (has_t) {
            T[0] = has_tl
                ? static_cast<uint8_t>((rawTL + 2 * rawT[0] + rawT[1] + 2) >> 2)
                : static_cast<uint8_t>((3 * rawT[0] + rawT[1] + 2) >> 2);
            for (int x = 1; x < 15; ++x) {
                T[x] = static_cast<uint8_t>((rawT[x - 1] + 2 * rawT[x] + rawT[x + 1] + 2) >> 2);
            }
            T[15] = static_cast<uint8_t>((rawT[14] + 3 * rawT[15] + 2) >> 2);
        } else {
            std::memset(T, 128, 16);
        }
        if (has_l) {
            L[0] = has_tl
                ? static_cast<uint8_t>((rawTL + 2 * rawL[0] + rawL[1] + 2) >> 2)
                : static_cast<uint8_t>((3 * rawL[0] + rawL[1] + 2) >> 2);
            for (int y = 1; y < 7; ++y) {
                L[y] = static_cast<uint8_t>((rawL[y - 1] + 2 * rawL[y] + rawL[y + 1] + 2) >> 2);
            }
            L[7] = static_cast<uint8_t>((rawL[6] + 3 * rawL[7] + 2) >> 2);
        } else {
            std::memset(L, 128, 8);
        }
        if (has_tl) {
            if (has_t && has_l) TL = static_cast<uint8_t>((rawL[0] + 2 * rawTL + rawT[0] + 2) >> 2);
            else if (has_t)     TL = static_cast<uint8_t>((3 * rawTL + rawT[0] + 2) >> 2);
            else if (has_l)     TL = static_cast<uint8_t>((3 * rawTL + rawL[0] + 2) >> 2);
        }

        switch (mode) {
        case 0: // Vertical
            if (has_t) {
                for (ptrdiff_t y = 0; y < 8; ++y) std::memcpy(dst + y * ys, T, 8);
                return;
            }
            break;
        case 1: // Horizontal
            if (has_l) {
                for (ptrdiff_t y = 0; y < 8; ++y) std::memset(dst + y * ys, L[y], 8);
                return;
            }
            break;
        case 3: // Diagonal Down-Left
            if (has_t) {
                for (ptrdiff_t y = 0; y < 8; ++y) {
                    for (ptrdiff_t x = 0; x < 8; ++x) {
                        dst[y * ys + x] = (x == 7 && y == 7)
                            ? static_cast<uint8_t>((T[14] + 3 * T[15] + 2) >> 2)
                            : static_cast<uint8_t>((T[x + y] + 2 * T[x + y + 1] + T[x + y + 2] + 2) >> 2);
                    }
                }
                return;
            }
            break;
        case 4: // Diagonal Down-Right
            if (has_l && has_t) {
                const uint8_t p[17] = {
                    L[7],L[6],L[5],L[4],L[3],L[2],L[1],L[0], TL,
                    T[0],T[1],T[2],T[3],T[4],T[5],T[6],T[7]
                };
                for (ptrdiff_t y = 0; y < 8; ++y) {
                    for (ptrdiff_t x = 0; x < 8; ++x) {
                        const int idx = 8 + static_cast<int>(x - y);
                        dst[y * ys + x] = static_cast<uint8_t>((p[idx - 1] + 2 * p[idx] + p[idx + 1] + 2) >> 2);
                    }
                }
                return;
            }
            break;
        case 5: // Vertical-Right
            if (has_l && has_t) {
                const uint8_t p[17] = {
                    L[7],L[6],L[5],L[4],L[3],L[2],L[1],L[0], TL,
                    T[0],T[1],T[2],T[3],T[4],T[5],T[6],T[7]
                };
                for (ptrdiff_t y = 0; y < 8; ++y) {
                    for (ptrdiff_t x = 0; x < 8; ++x) {
                        const int zVR = 2 * static_cast<int>(x) - static_cast<int>(y);
                        if (zVR >= 0 && (zVR & 1) == 0) {
                            const int idx = 8 + (zVR >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + p[idx + 1] + 1) >> 1);
                        } else if (zVR >= 1 && (zVR & 1) == 1) {
                            const int idx = 8 + (zVR >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        } else if (zVR == -1) {
                            dst[y * ys + x] = static_cast<uint8_t>((L[0] + 2 * TL + T[0] + 2) >> 2);
                        } else {
                            const int k = static_cast<int>(y) - 2 * static_cast<int>(x);
                            const int idx = 8 - k;
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        }
                    }
                }
                return;
            }
            break;
        case 6: // Horizontal-Down
            if (has_l && has_t) {
                const uint8_t p[17] = {
                    T[7],T[6],T[5],T[4],T[3],T[2],T[1],T[0], TL,
                    L[0],L[1],L[2],L[3],L[4],L[5],L[6],L[7]
                };
                for (ptrdiff_t y = 0; y < 8; ++y) {
                    for (ptrdiff_t x = 0; x < 8; ++x) {
                        const int zHD = 2 * static_cast<int>(y) - static_cast<int>(x);
                        if (zHD >= 0 && (zHD & 1) == 0) {
                            const int idx = 8 + (zHD >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + p[idx + 1] + 1) >> 1);
                        } else if (zHD >= 1 && (zHD & 1) == 1) {
                            const int idx = 8 + (zHD >> 1);
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        } else if (zHD == -1) {
                            dst[y * ys + x] = static_cast<uint8_t>((L[0] + 2 * TL + T[0] + 2) >> 2);
                        } else {
                            const int k = static_cast<int>(x) - 2 * static_cast<int>(y);
                            const int idx = 8 - k;
                            dst[y * ys + x] = static_cast<uint8_t>((p[idx] + 2 * p[idx + 1] + p[idx + 2] + 2) >> 2);
                        }
                    }
                }
                return;
            }
            break;
        case 7: // Vertical-Left
            if (has_t) {
                for (ptrdiff_t y = 0; y < 8; ++y) {
                    for (ptrdiff_t x = 0; x < 8; ++x) {
                        const int idx = static_cast<int>(x) + static_cast<int>(y >> 1);
                        if ((y & 1) == 0) {
                            dst[y * ys + x] = static_cast<uint8_t>((T[idx] + T[idx + 1] + 1) >> 1);
                        } else {
                            dst[y * ys + x] = static_cast<uint8_t>((T[idx] + 2 * T[idx + 1] + T[idx + 2] + 2) >> 2);
                        }
                    }
                }
                return;
            }
            break;
        case 8: // Horizontal-Up
            if (has_l) {
                for (ptrdiff_t y = 0; y < 8; ++y) {
                    for (ptrdiff_t x = 0; x < 8; ++x) {
                        const int zHU = static_cast<int>(x) + 2 * static_cast<int>(y);
                        if (zHU < 13) {
                            const int idx = static_cast<int>(y) + static_cast<int>(x >> 1);
                            if ((zHU & 1) == 0) {
                                dst[y * ys + x] = static_cast<uint8_t>((L[idx] + L[idx + 1] + 1) >> 1);
                            } else {
                                dst[y * ys + x] = static_cast<uint8_t>((L[idx] + 2 * L[idx + 1] + L[idx + 2] + 2) >> 2);
                            }
                        } else if (zHU == 13) {
                            dst[y * ys + x] = static_cast<uint8_t>((L[6] + 3 * L[7] + 2) >> 2);
                        } else {
                            dst[y * ys + x] = L[7];
                        }
                    }
                }
                return;
            }
            break;
        default:
            break;
        }

        // Mode 2: DC (uses filtered T/L)
        int sum = 0, cnt = 0;
        if (has_t) { for (int i = 0; i < 8; ++i) sum += T[i]; cnt += 8; }
        if (has_l) { for (int i = 0; i < 8; ++i) sum += L[i]; cnt += 8; }
        const uint8_t dc = cnt ? static_cast<uint8_t>((sum + (cnt >> 1)) / cnt) : 128;
        for (ptrdiff_t y = 0; y < 8; ++y) std::memset(dst + y * ys, dc, 8);
    }

    // ITU-T H.264 §8.3.4: 8x8 Chroma Intra Prediction (DC with per-4x4 sub-block rule, H, V, Plane)
    void pred_chroma8x8(std::vector<uint8_t>& plane, uint32_t mbx, uint32_t mby,
                        int mode, bool has_l, bool has_t) {
        const ptrdiff_t cs = static_cast<ptrdiff_t>(c_stride_);
        const ptrdiff_t x0 = static_cast<ptrdiff_t>(mbx * 8u);
        const ptrdiff_t y0 = static_cast<ptrdiff_t>(mby * 8u);
        uint8_t* dst = plane.data() + y0 * cs + x0;

        if (mode == 1 && has_l) { // Horizontal
            for (ptrdiff_t y = 0; y < 8; ++y) std::memset(dst + y * cs, dst[y * cs - 1], 8);
        } else if (mode == 2 && has_t) { // Vertical
            const uint8_t* top = dst - cs;
            for (ptrdiff_t y = 0; y < 8; ++y) std::memcpy(dst + y * cs, top, 8);
        } else if (mode == 3 && has_l && has_t) { // Plane
            int H = 0, V = 0;
            const uint8_t* top = dst - cs;
            for (int i = 0; i < 4; ++i) {
                H += (i + 1) * (static_cast<int>(top[4 + i]) - static_cast<int>(top[2 - i]));
                V += (i + 1) * (static_cast<int>(dst[static_cast<ptrdiff_t>(4 + i) * cs - 1]) -
                                static_cast<int>(dst[static_cast<ptrdiff_t>(2 - i) * cs - 1]));
            }
            const int a = 16 * (static_cast<int>(dst[7 * cs - 1]) + static_cast<int>(top[7]));
            const int b = (17 * H + 16) >> 5;
            const int c = (17 * V + 16) >> 5;
            for (ptrdiff_t y = 0; y < 8; ++y)
                for (ptrdiff_t x = 0; x < 8; ++x)
                    dst[y * cs + x] = h264_detail::clamp8((a + b * static_cast<int>(x - 3) + c * static_cast<int>(y - 3) + 16) >> 5);
        } else { // Mode 0: DC (§8.3.4.1)
            auto sum4_t = [&](int ox) {
                int s = 0;
                for (int i = 0; i < 4; ++i) s += dst[-cs + ox + i];
                return s;
            };
            auto sum4_l = [&](int oy) {
                int s = 0;
                for (int i = 0; i < 4; ++i) s += dst[static_cast<ptrdiff_t>(oy + i) * cs - 1];
                return s;
            };
            uint8_t dc[4];
            if (has_t && has_l) {
                dc[0] = static_cast<uint8_t>((sum4_t(0) + sum4_l(0) + 4) >> 3);
                dc[1] = static_cast<uint8_t>((sum4_t(4) + 2) >> 2);
                dc[2] = static_cast<uint8_t>((sum4_l(4) + 2) >> 2);
                dc[3] = static_cast<uint8_t>((sum4_t(4) + sum4_l(4) + 4) >> 3);
            } else if (has_t) {
                dc[0] = dc[2] = static_cast<uint8_t>((sum4_t(0) + 2) >> 2);
                dc[1] = dc[3] = static_cast<uint8_t>((sum4_t(4) + 2) >> 2);
            } else if (has_l) {
                dc[0] = dc[1] = static_cast<uint8_t>((sum4_l(0) + 2) >> 2);
                dc[2] = dc[3] = static_cast<uint8_t>((sum4_l(4) + 2) >> 2);
            } else {
                dc[0] = dc[1] = dc[2] = dc[3] = 128;
            }
            for (ptrdiff_t y = 0; y < 4; ++y) {
                std::memset(dst + y * cs, dc[0], 4);
                std::memset(dst + y * cs + 4, dc[1], 4);
                std::memset(dst + (y + 4) * cs, dc[2], 4);
                std::memset(dst + (y + 4) * cs + 4, dc[3], 4);
            }
        }
    }

    // ========================================================================
    // Motion Compensation (Single-List & Bi-Prediction via dsp_ops().mc_bilinear_row)
    // ========================================================================

    void mc_plane_to_buf(const uint8_t* ref, ptrdiff_t ref_stride, int ref_w, int ref_h,
                         uint8_t* dst, ptrdiff_t dst_stride,
                         int x0, int y0, uint32_t bw, uint32_t bh,
                         int mvx, int mvy, bool is_chroma) const {
        const int ix = x0 + (is_chroma ? (mvx >> 3) : (mvx >> 2));
        const int iy = y0 + (is_chroma ? (mvy >> 3) : (mvy >> 2));
        const int fx = is_chroma ? ((mvx & 7) * 2) : ((mvx & 3) * 4);
        const int fy = is_chroma ? ((mvy & 7) * 2) : ((mvy & 3) * 4);
        const int max_x = ref_w - 1;
        const int max_y = ref_h - 1;

        uint8_t r0[17], r1[17];
        const auto mc_row = dsp_ops().mc_bilinear_row;
        for (uint32_t r = 0; r < bh; ++r) {
            const int sy0 = std::clamp(iy + static_cast<int>(r), 0, max_y);
            const int sy1 = std::clamp(sy0 + 1, 0, max_y);
            const uint8_t* p0 = ref + static_cast<ptrdiff_t>(sy0) * ref_stride;
            const uint8_t* p1 = ref + static_cast<ptrdiff_t>(sy1) * ref_stride;
            for (uint32_t c = 0; c <= bw; ++c) {
                const int sx = std::clamp(ix + static_cast<int>(c), 0, max_x);
                r0[c] = p0[sx];
                r1[c] = p1[sx];
            }
            mc_row(dst + static_cast<ptrdiff_t>(r) * dst_stride, r0, r1, bw, fx, fy);
        }
    }

    void mc_block(uint32_t x0, uint32_t y0, uint32_t bw, uint32_t bh,
                  const DpbFrame* ref0, int mvx0, int mvy0,
                  const DpbFrame* ref1, int mvx1, int mvy1) {
        const ptrdiff_t ys = static_cast<ptrdiff_t>(y_stride_);
        const ptrdiff_t cs = static_cast<ptrdiff_t>(c_stride_);
        const int yw = static_cast<int>(y_stride_);
        const int yh = static_cast<int>(sps_.mb_h * 16u);
        const int cw = static_cast<int>(c_stride_);
        const int ch = static_cast<int>(sps_.mb_h * 8u);

        const uint32_t cx0 = x0 >> 1, cy0 = y0 >> 1, cbw = bw >> 1, cbh = bh >> 1;
        uint8_t* dst_y = cur_y_.data() + static_cast<ptrdiff_t>(y0) * ys + static_cast<ptrdiff_t>(x0);
        uint8_t* dst_u = cur_u_.data() + static_cast<ptrdiff_t>(cy0) * cs + static_cast<ptrdiff_t>(cx0);
        uint8_t* dst_v = cur_v_.data() + static_cast<ptrdiff_t>(cy0) * cs + static_cast<ptrdiff_t>(cx0);

        const bool has0 = (ref0 != nullptr && !ref0->y.empty());
        const bool has1 = (ref1 != nullptr && !ref1->y.empty());
        if (!has0 && !has1) {
            for (uint32_t r = 0; r < bh; ++r) std::memset(dst_y + static_cast<ptrdiff_t>(r) * ys, 128, bw);
            for (uint32_t r = 0; r < cbh; ++r) {
                std::memset(dst_u + static_cast<ptrdiff_t>(r) * cs, 128, cbw);
                std::memset(dst_v + static_cast<ptrdiff_t>(r) * cs, 128, cbw);
            }
            return;
        }
        if (has0 && !has1) {
            mc_plane_to_buf(ref0->y.data(), ys, yw, yh, dst_y, ys, static_cast<int>(x0), static_cast<int>(y0), bw, bh, mvx0, mvy0, false);
            mc_plane_to_buf(ref0->u.data(), cs, cw, ch, dst_u, cs, static_cast<int>(cx0), static_cast<int>(cy0), cbw, cbh, mvx0, mvy0, true);
            mc_plane_to_buf(ref0->v.data(), cs, cw, ch, dst_v, cs, static_cast<int>(cx0), static_cast<int>(cy0), cbw, cbh, mvx0, mvy0, true);
            return;
        }
        if (!has0 && has1) {
            mc_plane_to_buf(ref1->y.data(), ys, yw, yh, dst_y, ys, static_cast<int>(x0), static_cast<int>(y0), bw, bh, mvx1, mvy1, false);
            mc_plane_to_buf(ref1->u.data(), cs, cw, ch, dst_u, cs, static_cast<int>(cx0), static_cast<int>(cy0), cbw, cbh, mvx1, mvy1, true);
            mc_plane_to_buf(ref1->v.data(), cs, cw, ch, dst_v, cs, static_cast<int>(cx0), static_cast<int>(cy0), cbw, cbh, mvx1, mvy1, true);
            return;
        }

        // Bi-predictive averaging (ITU-T H.264 §8.4.2.3.1): (pred0 + pred1 + 1) >> 1
        uint8_t p0[256], p1[256];
        mc_plane_to_buf(ref0->y.data(), ys, yw, yh, p0, 16, static_cast<int>(x0), static_cast<int>(y0), bw, bh, mvx0, mvy0, false);
        mc_plane_to_buf(ref1->y.data(), ys, yw, yh, p1, 16, static_cast<int>(x0), static_cast<int>(y0), bw, bh, mvx1, mvy1, false);
        for (uint32_t r = 0; r < bh; ++r) {
            uint8_t* d = dst_y + static_cast<ptrdiff_t>(r) * ys;
            for (uint32_t c = 0; c < bw; ++c) {
                d[c] = static_cast<uint8_t>((static_cast<int>(p0[r * 16u + c]) + static_cast<int>(p1[r * 16u + c]) + 1) >> 1);
            }
        }
        auto bipred_chroma = [&](const std::vector<uint8_t>& rf0, const std::vector<uint8_t>& rf1, uint8_t* dst) {
            uint8_t cp0[64], cp1[64];
            mc_plane_to_buf(rf0.data(), cs, cw, ch, cp0, 8, static_cast<int>(cx0), static_cast<int>(cy0), cbw, cbh, mvx0, mvy0, true);
            mc_plane_to_buf(rf1.data(), cs, cw, ch, cp1, 8, static_cast<int>(cx0), static_cast<int>(cy0), cbw, cbh, mvx1, mvy1, true);
            for (uint32_t r = 0; r < cbh; ++r) {
                uint8_t* d = dst + static_cast<ptrdiff_t>(r) * cs;
                for (uint32_t c = 0; c < cbw; ++c) {
                    d[c] = static_cast<uint8_t>((static_cast<int>(cp0[r * 8u + c]) + static_cast<int>(cp1[r * 8u + c]) + 1) >> 1);
                }
            }
        };
        bipred_chroma(ref0->u, ref1->u, dst_u);
        bipred_chroma(ref0->v, ref1->v, dst_v);
    }

    // ========================================================================
    // Multi-Frame DPB & Reference Picture List Construction (§8.2.1, §8.2.4)
    // ========================================================================

    int32_t compute_poc(uint32_t frame_num, uint32_t poc_lsb, bool is_idr, bool is_ref) {
        if (sps_.poc_type == 0) {
            const int32_t max_poc_lsb = 1 << sps_.log2_max_poc_lsb;
            int32_t poc_msb = prev_poc_msb_;
            if (is_idr) {
                poc_msb = 0;
                prev_poc_lsb_ = 0;
                prev_poc_msb_ = 0;
            } else {
                const int32_t lsb = static_cast<int32_t>(poc_lsb);
                if (lsb < prev_poc_lsb_ && (prev_poc_lsb_ - lsb) >= (max_poc_lsb >> 1)) {
                    poc_msb = prev_poc_msb_ + max_poc_lsb;
                } else if (lsb > prev_poc_lsb_ && (lsb - prev_poc_lsb_) > (max_poc_lsb >> 1)) {
                    poc_msb = prev_poc_msb_ - max_poc_lsb;
                }
            }
            const int32_t poc = poc_msb + static_cast<int32_t>(poc_lsb);
            if (is_ref) {
                prev_poc_msb_ = poc_msb;
                prev_poc_lsb_ = static_cast<int32_t>(poc_lsb);
            }
            return poc;
        }
        // poc_type == 2 (or fallback)
        return is_ref ? static_cast<int32_t>(frame_num * 2u)
                      : (frame_num > 0 ? static_cast<int32_t>(frame_num * 2u - 1u) : 0);
    }

    void build_ref_lists(uint32_t slice_type, int32_t cur_poc, uint32_t cur_frame_num,
                         uint32_t num_l0, uint32_t num_l1,
                         std::vector<const DpbFrame*>& list0,
                         std::vector<const DpbFrame*>& list1) const {
        list0.clear();
        list1.clear();
        if (dpb_.empty()) return;

        const uint32_t max_fn = 1u << sps_.log2_max_frame_num;
        auto pic_num = [&](const DpbFrame& f) -> int32_t {
            int32_t fn = static_cast<int32_t>(f.frame_num);
            if (f.frame_num > cur_frame_num) fn -= static_cast<int32_t>(max_fn);
            return fn;
        };

        std::vector<const DpbFrame*> short_term;
        for (const auto& f : dpb_) {
            if (f.valid && !f.is_long_term) short_term.push_back(&f);
        }

        if (slice_type == 0 || slice_type == 3) { // P / SP slice: descending PicNum
            std::sort(short_term.begin(), short_term.end(), [&](const DpbFrame* a, const DpbFrame* b) {
                return pic_num(*a) > pic_num(*b);
            });
            list0 = short_term;
        } else if (slice_type == 1) { // B slice: POC ordering (§8.2.4.2.3)
            std::vector<const DpbFrame*> past, future;
            for (const DpbFrame* f : short_term) {
                if (f->poc < cur_poc) past.push_back(f);
                else future.push_back(f);
            }
            auto desc_poc = [](const DpbFrame* a, const DpbFrame* b) { return a->poc > b->poc; };
            auto asc_poc  = [](const DpbFrame* a, const DpbFrame* b) { return a->poc < b->poc; };
            std::sort(past.begin(), past.end(), desc_poc);
            std::sort(future.begin(), future.end(), asc_poc);

            // L0: past (desc) then future (asc)
            list0 = past;
            list0.insert(list0.end(), future.begin(), future.end());

            // L1: future (asc) then past (desc)
            list1 = future;
            list1.insert(list1.end(), past.begin(), past.end());

            if (list1.size() > 1 && list1 == list0) {
                std::swap(list1[0], list1[1]);
            }
        }

        // Pad lists up to active count if needed (defensive for streams with sparse DPB)
        if (!list0.empty()) {
            while (list0.size() < num_l0) list0.push_back(list0.back());
            if (list0.size() > num_l0) list0.resize(num_l0);
        }
        if (slice_type == 1 && !list1.empty()) {
            while (list1.size() < num_l1) list1.push_back(list1.back());
            if (list1.size() > num_l1) list1.resize(num_l1);
        }
    }

    void apply_rplm(std::vector<const DpbFrame*>& list, uint32_t cur_frame_num,
                    const std::vector<std::pair<uint32_t, uint32_t>>& cmds) const {
        if (cmds.empty() || dpb_.empty()) return;
        const uint32_t max_fn = 1u << sps_.log2_max_frame_num;
        int32_t pred_pic_num = static_cast<int32_t>(cur_frame_num);
        size_t ref_idx = 0;
        for (const auto& cmd : cmds) {
            const uint32_t op = cmd.first;
            const uint32_t val = cmd.second;
            if (op == 0 || op == 1) {
                const int32_t diff = static_cast<int32_t>(val + 1u);
                int32_t target = (op == 0) ? (pred_pic_num - diff) : (pred_pic_num + diff);
                if (target < 0) target += static_cast<int32_t>(max_fn);
                if (target >= static_cast<int32_t>(max_fn)) target -= static_cast<int32_t>(max_fn);
                pred_pic_num = target;
                const DpbFrame* found = nullptr;
                for (const auto& f : dpb_) {
                    if (f.valid && !f.is_long_term && static_cast<int32_t>(f.frame_num) == target) {
                        found = &f;
                        break;
                    }
                }
                if (found && ref_idx < list.size()) {
                    // Shift elements right and insert at ref_idx, removing duplicate later
                    list.insert(list.begin() + static_cast<ptrdiff_t>(ref_idx), found);
                    for (size_t k = ref_idx + 1; k < list.size(); ++k) {
                        if (list[k] == found) { list.erase(list.begin() + static_cast<ptrdiff_t>(k)); break; }
                    }
                    if (list.size() > kMaxDpbFrames) list.pop_back();
                }
                ++ref_idx;
            } else if (op == 2) {
                ++ref_idx;
            }
        }
    }

    void store_dpb_frame(uint32_t frame_num, int32_t poc, bool is_idr,
                         const std::vector<std::pair<uint32_t, uint32_t>>& mmco) {
        if (is_idr) dpb_.clear();
        const uint32_t max_fn = 1u << sps_.log2_max_frame_num;
        for (const auto& op : mmco) {
            if (op.first == 1) { // Unmark short-term reference
                int32_t target = static_cast<int32_t>(frame_num) - static_cast<int32_t>(op.second + 1u);
                if (target < 0) target += static_cast<int32_t>(max_fn);
                for (auto it = dpb_.begin(); it != dpb_.end(); ++it) {
                    if (!it->is_long_term && static_cast<int32_t>(it->frame_num) == target) {
                        dpb_.erase(it);
                        break;
                    }
                }
            } else if (op.first == 5) { // Clear all
                dpb_.clear();
            }
        }

        const size_t max_refs = std::clamp<size_t>(sps_.max_num_ref_frames, 1u, kMaxDpbFrames);
        while (dpb_.size() >= max_refs) {
            dpb_.erase(dpb_.begin());
        }

        DpbFrame f;
        f.valid = true;
        f.frame_num = frame_num;
        f.poc = poc;
        f.mb_w = sps_.mb_w;
        f.mb_h = sps_.mb_h;
        f.y = cur_y_;
        f.u = cur_u_;
        f.v = cur_v_;
        f.mv_l0_x = mv_x_[0];
        f.mv_l0_y = mv_y_[0];
        f.ref_l0 = ref_idx_[0];
        f.is_intra_4x4.resize(mv_x_[0].size(), 0);
        const uint32_t bw4 = sps_.mb_w * 4u;
        for (uint32_t mby = 0; mby < sps_.mb_h; ++mby) {
            for (uint32_t mbx = 0; mbx < sps_.mb_w; ++mbx) {
                uint8_t intr = mbs_[mby * sps_.mb_w + mbx].is_intra;
                for (uint32_t dy = 0; dy < 4; ++dy)
                    for (uint32_t dx = 0; dx < 4; ++dx)
                        f.is_intra_4x4[(mby * 4u + dy) * bw4 + mbx * 4u + dx] = intr;
            }
        }
        dpb_.push_back(std::move(f));
    }

    // ========================================================================
    // Median MV Prediction & B_Direct Derivation (§8.4.1)
    // ========================================================================

    bool is_blk4_avail(int bx, int by, uint32_t cur_slice_id) const {
        if (bx < 0 || by < 0 || bx >= static_cast<int>(sps_.mb_w * 4u) ||
            by >= static_cast<int>(sps_.mb_h * 4u)) return false;
        const uint32_t mb_idx = static_cast<uint32_t>(by >> 2) * sps_.mb_w + static_cast<uint32_t>(bx >> 2);
        return mbs_[mb_idx].slice_id == cur_slice_id;
    }

    // Check if top-right neighbor C at (cx, cy) has already been decoded relative to (bx, by)
    bool is_mv_c_avail(int bx, int by, int bw4, uint32_t cur_slice_id) const {
        const int cx = bx + bw4;
        const int cy = by - 1;
        if (!is_blk4_avail(cx, cy, cur_slice_id)) return false;
        const int cur_mbx = bx >> 2, cur_mby = by >> 2;
        const int c_mbx = cx >> 2, c_mby = cy >> 2;
        if (c_mby < cur_mby) return true; // In row above (already decoded, including top-right MB)
        if (c_mbx > cur_mbx) return false; // In MB to the right (not yet decoded)
        // Inside same MB: only available if (cx&3, cy&3) precedes (bx&3, by&3) in 4x4 scan order
        const int lx = cx & 3, ly = cy & 3;
        const int cur_lx = bx & 3, cur_ly = by & 3;
        auto scan_pos = [](int x, int y) { return ((y >> 1) * 2 + (x >> 1)) * 4 + (y & 1) * 2 + (x & 1); };
        return scan_pos(lx, ly) < scan_pos(cur_lx, cur_ly);
    }

    void predict_mv(int bx, int by, int bw4, int bh4, int list, int8_t ref,
                    uint32_t cur_slice_id, int& out_x, int& out_y) const {
        const uint32_t stride4 = sps_.mb_w * 4u;
        const bool avail_a = is_blk4_avail(bx - 1, by, cur_slice_id);
        const bool avail_b = is_blk4_avail(bx, by - 1, cur_slice_id);
        bool avail_c = is_mv_c_avail(bx, by, bw4, cur_slice_id);
        int cx = bx + bw4, cy = by - 1;
        if (!avail_c) {
            avail_c = is_blk4_avail(bx - 1, by - 1, cur_slice_id);
            cx = bx - 1;
            cy = by - 1;
        }

        auto get_n = [&](bool avail, int nx, int ny, int& mx, int& my, int8_t& rf) {
            if (!avail) { mx = 0; my = 0; rf = -2; return; }
            const size_t idx = static_cast<size_t>(ny) * stride4 + static_cast<size_t>(nx);
            rf = ref_idx_[list][idx];
            if (rf >= 0) {
                mx = mv_x_[list][idx];
                my = mv_y_[list][idx];
            } else {
                mx = 0; my = 0;
            }
        };

        int ax, ay, bvx, bvy, cvx, cvy;
        int8_t ra, rb, rc;
        get_n(avail_a, bx - 1, by, ax, ay, ra);
        get_n(avail_b, bx, by - 1, bvx, bvy, rb);
        get_n(avail_c, cx, cy, cvx, cvy, rc);

        // Directional rules for 16x8 and 8x16 (§8.4.1.3.1)
        if (bw4 == 4 && bh4 == 2) {
            if ((by & 3) == 0 && rb == ref) { out_x = bvx; out_y = bvy; return; }
            if ((by & 3) == 2 && ra == ref) { out_x = ax;  out_y = ay;  return; }
        } else if (bw4 == 2 && bh4 == 4) {
            if ((bx & 3) == 0 && ra == ref) { out_x = ax;  out_y = ay;  return; }
            if ((bx & 3) == 2 && rc == ref) { out_x = cvx; out_y = cvy; return; }
        }

        // Only A available -> return A
        if (avail_a && !avail_b && !avail_c) {
            out_x = ax;
            out_y = ay;
            return;
        }

        const int match_a = (ra == ref) ? 1 : 0;
        const int match_b = (rb == ref) ? 1 : 0;
        const int match_c = (rc == ref) ? 1 : 0;
        if (match_a + match_b + match_c == 1) {
            if (match_a)      { out_x = ax;  out_y = ay;  }
            else if (match_b) { out_x = bvx; out_y = bvy; }
            else              { out_x = cvx; out_y = cvy; }
            return;
        }

        out_x = h264_detail::median3(ax, bvx, cvx);
        out_y = h264_detail::median3(ay, bvy, cvy);
    }

    // ITU-T H.264 §8.4.1.1: P_Skip MV derivation
    void predict_mv_pskip(int bx, int by, uint32_t cur_slice_id, int& out_x, int& out_y) const {
        const uint32_t stride4 = sps_.mb_w * 4u;
        const bool avail_a = is_blk4_avail(bx - 1, by, cur_slice_id);
        const bool avail_b = is_blk4_avail(bx, by - 1, cur_slice_id);
        if (!avail_a || !avail_b) { out_x = 0; out_y = 0; return; }
        const size_t ia = static_cast<size_t>(by) * stride4 + static_cast<size_t>(bx - 1);
        const size_t ib = static_cast<size_t>(by - 1) * stride4 + static_cast<size_t>(bx);
        if ((ref_idx_[0][ia] == 0 && mv_x_[0][ia] == 0 && mv_y_[0][ia] == 0) ||
            (ref_idx_[0][ib] == 0 && mv_x_[0][ib] == 0 && mv_y_[0][ib] == 0)) {
            out_x = 0; out_y = 0; return;
        }
        predict_mv(bx, by, 4, 4, 0, 0, cur_slice_id, out_x, out_y);
    }

    // ITU-T H.264 §8.4.1.2: Spatial / Temporal B_Direct derivation for an 8x8 or 16x16 region
    void derive_b_direct(int bx, int by, int bw4, int bh4, bool spatial,
                         uint32_t cur_slice_id, int32_t cur_poc,
                         const std::vector<const DpbFrame*>& list0,
                         const std::vector<const DpbFrame*>& list1,
                         int8_t& out_r0, int& out_x0, int& out_y0,
                         int8_t& out_r1, int& out_x1, int& out_y1) const {
        const uint32_t stride4 = sps_.mb_w * 4u;
        out_r0 = -1; out_x0 = 0; out_y0 = 0;
        out_r1 = -1; out_x1 = 0; out_y1 = 0;

        if (spatial) {
            auto min_ref = [&](int list) -> int8_t {
                const bool aa = is_blk4_avail(bx - 1, by, cur_slice_id);
                const bool ab = is_blk4_avail(bx, by - 1, cur_slice_id);
                bool ac = is_mv_c_avail(bx, by, bw4, cur_slice_id);
                int cx = bx + bw4, cy = by - 1;
                if (!ac) { ac = is_blk4_avail(bx - 1, by - 1, cur_slice_id); cx = bx - 1; cy = by - 1; }
                int8_t best = 127;
                auto chk = [&](bool av, int nx, int ny) {
                    if (!av) return;
                    int8_t r = ref_idx_[list][static_cast<size_t>(ny) * stride4 + static_cast<size_t>(nx)];
                    if (r >= 0 && r < best) best = r;
                };
                chk(aa, bx - 1, by);
                chk(ab, bx, by - 1);
                chk(ac, cx, cy);
                return (best == 127) ? static_cast<int8_t>(-1) : best;
            };
            out_r0 = min_ref(0);
            out_r1 = min_ref(1);
            if (out_r0 < 0 && out_r1 < 0) {
                out_r0 = list0.empty() ? static_cast<int8_t>(-1) : static_cast<int8_t>(0);
                out_r1 = list1.empty() ? static_cast<int8_t>(-1) : static_cast<int8_t>(0);
                return;
            }
            bool col_zero = false;
            if (!list1.empty() && list1[0] != nullptr && !list1[0]->ref_l0.empty()) {
                const size_t ci = static_cast<size_t>(by) * stride4 + static_cast<size_t>(bx);
                if (ci < list1[0]->ref_l0.size() && list1[0]->ref_l0[ci] == 0 &&
                    std::abs(list1[0]->mv_l0_x[ci]) <= 1 && std::abs(list1[0]->mv_l0_y[ci]) <= 1) {
                    col_zero = true;
                }
            }
            if (out_r0 >= 0) {
                if (col_zero && out_r0 == 0) { out_x0 = 0; out_y0 = 0; }
                else predict_mv(bx, by, bw4, bh4, 0, out_r0, cur_slice_id, out_x0, out_y0);
            }
            if (out_r1 >= 0) {
                if (col_zero && out_r1 == 0) { out_x1 = 0; out_y1 = 0; }
                else predict_mv(bx, by, bw4, bh4, 1, out_r1, cur_slice_id, out_x1, out_y1);
            }
            return;
        }

        // Temporal direct (§8.4.1.2.3)
        out_r0 = list0.empty() ? static_cast<int8_t>(-1) : static_cast<int8_t>(0);
        out_r1 = list1.empty() ? static_cast<int8_t>(-1) : static_cast<int8_t>(0);
        if (out_r0 < 0 || out_r1 < 0 || !list1[0] || !list0[0]) return;
        const DpbFrame* col = list1[0];
        const size_t ci = static_cast<size_t>(by) * stride4 + static_cast<size_t>(bx);
        if (ci >= col->ref_l0.size() || col->is_intra_4x4[ci] || col->ref_l0[ci] < 0) return;
        const int32_t td = std::clamp<int32_t>(col->poc - list0[0]->poc, -128, 127);
        if (td == 0) return;
        const int32_t tb = std::clamp<int32_t>(cur_poc - list0[0]->poc, -128, 127);
        const int32_t tx = (16384 + std::abs(td / 2)) / td;
        const int32_t dist_scale = std::clamp<int32_t>((tb * tx + 32) >> 6, -1024, 1023);
        out_x0 = (dist_scale * col->mv_l0_x[ci] + 128) >> 8;
        out_y0 = (dist_scale * col->mv_l0_y[ci] + 128) >> 8;
        out_x1 = out_x0 - col->mv_l0_x[ci];
        out_y1 = out_y0 - col->mv_l0_y[ci];
    }

    // ========================================================================
    // In-Loop Deblocking Filter (ITU-T H.264 §8.7)
    // ========================================================================

    static void deblock_edge_luma(uint8_t* p, ptrdiff_t step, ptrdiff_t line_stride,
                                  int bS, int alpha, int beta, int tc0) {
        if (bS <= 0 || alpha == 0) return;
        for (ptrdiff_t i = 0; i < 4; ++i) {
            uint8_t* q = p + i * line_stride;
            const int p0 = q[-step], p1 = q[-2 * step], p2 = q[-3 * step], p3 = q[-4 * step];
            const int q0 = q[0],     q1 = q[step],      q2 = q[2 * step],  q3 = q[3 * step];
            if (std::abs(p0 - q0) >= alpha || std::abs(p1 - p0) >= beta || std::abs(q1 - q0) >= beta) {
                continue;
            }
            const bool ap = std::abs(p2 - p0) < beta;
            const bool aq = std::abs(q2 - q0) < beta;
            if (bS < 4) {
                const int tc = tc0 + (ap ? 1 : 0) + (aq ? 1 : 0);
                if (tc <= 0) continue;
                const int delta = std::clamp((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);
                q[-step] = h264_detail::clamp8(p0 + delta);
                q[0]     = h264_detail::clamp8(q0 - delta);
                if (ap && tc0 > 0) {
                    const int dp1 = std::clamp((p2 + ((p0 + q0 + 1) >> 1) - 2 * p1) >> 1, -tc0, tc0);
                    q[-2 * step] = h264_detail::clamp8(p1 + dp1);
                }
                if (aq && tc0 > 0) {
                    const int dq1 = std::clamp((q2 + ((p0 + q0 + 1) >> 1) - 2 * q1) >> 1, -tc0, tc0);
                    q[step] = h264_detail::clamp8(q1 + dq1);
                }
            } else { // bS == 4 (strong filtering, §8.7.2.4)
                const bool small_gap = std::abs(p0 - q0) < ((alpha >> 2) + 2);
                if (ap && small_gap) {
                    q[-step]     = static_cast<uint8_t>((p2 + 2 * p1 + 2 * p0 + 2 * q0 + q1 + 4) >> 3);
                    q[-2 * step] = static_cast<uint8_t>((p2 + p1 + p0 + q0 + 2) >> 2);
                    q[-3 * step] = static_cast<uint8_t>((2 * p3 + 3 * p2 + p1 + p0 + q0 + 4) >> 3);
                } else {
                    q[-step] = static_cast<uint8_t>((2 * p1 + p0 + q1 + 2) >> 2);
                }
                if (aq && small_gap) {
                    q[0]        = static_cast<uint8_t>((p1 + 2 * p0 + 2 * q0 + 2 * q1 + q2 + 4) >> 3);
                    q[step]     = static_cast<uint8_t>((p0 + q0 + q1 + q2 + 2) >> 2);
                    q[2 * step] = static_cast<uint8_t>((2 * q3 + 3 * q2 + q1 + q0 + p0 + 4) >> 3);
                } else {
                    q[0] = static_cast<uint8_t>((2 * q1 + q0 + p1 + 2) >> 2);
                }
            }
        }
    }

    static void deblock_edge_chroma(uint8_t* p, ptrdiff_t step, ptrdiff_t line_stride,
                                    int bS, int alpha, int beta, int tc0) {
        if (bS <= 0 || alpha == 0) return;
        for (ptrdiff_t i = 0; i < 2; ++i) {
            uint8_t* q = p + i * line_stride;
            const int p0 = q[-step], p1 = q[-2 * step];
            const int q0 = q[0],     q1 = q[step];
            if (std::abs(p0 - q0) >= alpha || std::abs(p1 - p0) >= beta || std::abs(q1 - q0) >= beta) {
                continue;
            }
            if (bS < 4) {
                const int tc = tc0 + 1;
                const int delta = std::clamp((((q0 - p0) * 4) + (p1 - q1) + 4) >> 3, -tc, tc);
                q[-step] = h264_detail::clamp8(p0 + delta);
                q[0]     = h264_detail::clamp8(q0 - delta);
            } else {
                q[-step] = static_cast<uint8_t>((2 * p1 + p0 + q1 + 2) >> 2);
                q[0]     = static_cast<uint8_t>((2 * q1 + q0 + p1 + 2) >> 2);
            }
        }
    }

    int calc_bs(uint32_t bx_p, uint32_t by_p, uint32_t bx_q, uint32_t by_q, bool is_mb_edge) const {
        const uint32_t mb_p = (by_p >> 2) * sps_.mb_w + (bx_p >> 2);
        const uint32_t mb_q = (by_q >> 2) * sps_.mb_w + (bx_q >> 2);
        if (mbs_[mb_p].is_intra || mbs_[mb_q].is_intra) {
            return is_mb_edge ? 4 : 3;
        }
        const uint32_t bw4 = sps_.mb_w * 4u;
        const size_t ip = static_cast<size_t>(by_p) * bw4 + bx_p;
        const size_t iq = static_cast<size_t>(by_q) * bw4 + bx_q;
        if (nz_y_[ip] > 0 || nz_y_[iq] > 0) return 2;

        const int8_t rp0 = ref_idx_[0][ip], rp1 = ref_idx_[1][ip];
        const int8_t rq0 = ref_idx_[0][iq], rq1 = ref_idx_[1][iq];
        if ((rp0 != rq0) || (rp1 != rq1)) return 1;
        if (rp0 >= 0 && (std::abs(mv_x_[0][ip] - mv_x_[0][iq]) >= 4 || std::abs(mv_y_[0][ip] - mv_y_[0][iq]) >= 4))
            return 1;
        if (rp1 >= 0 && (std::abs(mv_x_[1][ip] - mv_x_[1][iq]) >= 4 || std::abs(mv_y_[1][ip] - mv_y_[1][iq]) >= 4))
            return 1;
        return 0;
    }

    void deblock_frame(uint32_t disable_idc, int alpha_off, int beta_off, uint32_t cur_slice_id) {
        if (disable_idc == 1) return;
        const ptrdiff_t ys = static_cast<ptrdiff_t>(y_stride_);
        const ptrdiff_t cs = static_cast<ptrdiff_t>(c_stride_);

        for (uint32_t mby = 0; mby < sps_.mb_h; ++mby) {
            for (uint32_t mbx = 0; mbx < sps_.mb_w; ++mbx) {
                const uint32_t mb_idx = mby * sps_.mb_w + mbx;
                const MbInfo& mb_q = mbs_[mb_idx];
                if (mb_q.slice_id != cur_slice_id) continue;
                const int qp_q = mb_q.is_pcm ? 0 : static_cast<int>(mb_q.qp);

                // 1. Vertical edges (4 luma edges at dx=0,4,8,12; 2 chroma edges at dx=0,4)
                for (uint32_t e = 0; e < 4; ++e) {
                    if (e == 0 && mbx == 0) continue;
                    if ((e == 1 || e == 3) && mb_q.transform_8x8) continue; // §8.7.1: skip internal 8x8 edges
                    const uint32_t mb_p_idx = (e == 0) ? (mb_idx - 1u) : mb_idx;
                    const MbInfo& mb_p = mbs_[mb_p_idx];
                    if (e == 0 && disable_idc == 2 && mb_p.slice_id != mb_q.slice_id) continue;

                    const int qp_p = mb_p.is_pcm ? 0 : static_cast<int>(mb_p.qp);
                    const int qp_av = (qp_p + qp_q + 1) >> 1;
                    const int idx_a = std::clamp(qp_av + alpha_off, 0, 51);
                    const int idx_b = std::clamp(qp_av + beta_off, 0, 51);
                    const int alpha = h264_detail::kDeblockAlpha[idx_a];
                    const int beta = h264_detail::kDeblockBeta[idx_b];

                    int bs_seg[4];
                    for (uint32_t seg = 0; seg < 4; ++seg) {
                        const uint32_t bx_q = mbx * 4u + e;
                        const uint32_t by_q = mby * 4u + seg;
                        bs_seg[seg] = calc_bs(bx_q - 1u, by_q, bx_q, by_q, e == 0);
                        if (bs_seg[seg] > 0 && alpha > 0) {
                            const int tc0 = (bs_seg[seg] < 4) ? h264_detail::kDeblockTc0[idx_a][bs_seg[seg] - 1] : 0;
                            uint8_t* ptr = cur_y_.data() +
                                           static_cast<ptrdiff_t>(by_q * 4u) * ys +
                                           static_cast<ptrdiff_t>(bx_q * 4u);
                            deblock_edge_luma(ptr, 1, ys, bs_seg[seg], alpha, beta, tc0);
                        }
                    }

                    // Chroma vertical edges correspond to luma edges e == 0 and e == 2
                    if ((e & 1u) == 0) {
                        const uint32_t cx = mbx * 8u + (e * 2u);
                        auto do_chroma_v = [&](std::vector<uint8_t>& plane, int c_off) {
                            const int qpc_p = h264_detail::kChromaQp[std::clamp(qp_p + c_off, 0, 51)];
                            const int qpc_q = h264_detail::kChromaQp[std::clamp(qp_q + c_off, 0, 51)];
                            const int qpc_av = (qpc_p + qpc_q + 1) >> 1;
                            const int c_ia = std::clamp(qpc_av + alpha_off, 0, 51);
                            const int c_ib = std::clamp(qpc_av + beta_off, 0, 51);
                            const int ca = h264_detail::kDeblockAlpha[c_ia];
                            const int cb = h264_detail::kDeblockBeta[c_ib];
                            if (ca == 0) return;
                            for (uint32_t seg = 0; seg < 4; ++seg) {
                                if (bs_seg[seg] <= 0) continue;
                                const int tc0 = (bs_seg[seg] < 4) ? h264_detail::kDeblockTc0[c_ia][bs_seg[seg] - 1] : 0;
                                uint8_t* ptr = plane.data() +
                                               static_cast<ptrdiff_t>(mby * 8u + seg * 2u) * cs +
                                               static_cast<ptrdiff_t>(cx);
                                deblock_edge_chroma(ptr, 1, cs, bs_seg[seg], ca, cb, tc0);
                            }
                        };
                        do_chroma_v(cur_u_, pps_.chroma_qp_off);
                        do_chroma_v(cur_v_, pps_.second_chroma_qp_off);
                    }
                }

                // 2. Horizontal edges (4 luma edges at dy=0,4,8,12; 2 chroma edges at dy=0,4)
                for (uint32_t e = 0; e < 4; ++e) {
                    if (e == 0 && mby == 0) continue;
                    if ((e == 1 || e == 3) && mb_q.transform_8x8) continue;
                    const uint32_t mb_p_idx = (e == 0) ? (mb_idx - sps_.mb_w) : mb_idx;
                    const MbInfo& mb_p = mbs_[mb_p_idx];
                    if (e == 0 && disable_idc == 2 && mb_p.slice_id != mb_q.slice_id) continue;

                    const int qp_p = mb_p.is_pcm ? 0 : static_cast<int>(mb_p.qp);
                    const int qp_av = (qp_p + qp_q + 1) >> 1;
                    const int idx_a = std::clamp(qp_av + alpha_off, 0, 51);
                    const int idx_b = std::clamp(qp_av + beta_off, 0, 51);
                    const int alpha = h264_detail::kDeblockAlpha[idx_a];
                    const int beta = h264_detail::kDeblockBeta[idx_b];

                    int bs_seg[4];
                    for (uint32_t seg = 0; seg < 4; ++seg) {
                        const uint32_t bx_q = mbx * 4u + seg;
                        const uint32_t by_q = mby * 4u + e;
                        bs_seg[seg] = calc_bs(bx_q, by_q - 1u, bx_q, by_q, e == 0);
                        if (bs_seg[seg] > 0 && alpha > 0) {
                            const int tc0 = (bs_seg[seg] < 4) ? h264_detail::kDeblockTc0[idx_a][bs_seg[seg] - 1] : 0;
                            uint8_t* ptr = cur_y_.data() +
                                           static_cast<ptrdiff_t>(by_q * 4u) * ys +
                                           static_cast<ptrdiff_t>(bx_q * 4u);
                            deblock_edge_luma(ptr, ys, 1, bs_seg[seg], alpha, beta, tc0);
                        }
                    }

                    if ((e & 1u) == 0) {
                        const uint32_t cy = mby * 8u + (e * 2u);
                        auto do_chroma_h = [&](std::vector<uint8_t>& plane, int c_off) {
                            const int qpc_p = h264_detail::kChromaQp[std::clamp(qp_p + c_off, 0, 51)];
                            const int qpc_q = h264_detail::kChromaQp[std::clamp(qp_q + c_off, 0, 51)];
                            const int qpc_av = (qpc_p + qpc_q + 1) >> 1;
                            const int c_ia = std::clamp(qpc_av + alpha_off, 0, 51);
                            const int c_ib = std::clamp(qpc_av + beta_off, 0, 51);
                            const int ca = h264_detail::kDeblockAlpha[c_ia];
                            const int cb = h264_detail::kDeblockBeta[c_ib];
                            if (ca == 0) return;
                            for (uint32_t seg = 0; seg < 4; ++seg) {
                                if (bs_seg[seg] <= 0) continue;
                                const int tc0 = (bs_seg[seg] < 4) ? h264_detail::kDeblockTc0[c_ia][bs_seg[seg] - 1] : 0;
                                uint8_t* ptr = plane.data() +
                                               static_cast<ptrdiff_t>(cy) * cs +
                                               static_cast<ptrdiff_t>(mbx * 8u + seg * 2u);
                                deblock_edge_chroma(ptr, cs, 1, bs_seg[seg], ca, cb, tc0);
                            }
                        };
                        do_chroma_h(cur_u_, pps_.chroma_qp_off);
                        do_chroma_h(cur_v_, pps_.second_chroma_qp_off);
                    }
                }
            }
        }
    }

    // ========================================================================
    // CABAC Syntax Element Decoders (§9.3.2 & §9.3.3)
    // ========================================================================

    int cabac_decode_mb_skip(h264_detail::CabacDecoder& cabac, uint32_t slice_type,
                             bool avail_a, const MbInfo* mb_a,
                             bool avail_b, const MbInfo* mb_b) const {
        const size_t base = (slice_type == 1) ? 24u : 11u;
        const size_t inc = (avail_a && !mb_a->is_skip ? 1u : 0u) +
                           (avail_b && !mb_b->is_skip ? 1u : 0u);
        return cabac.decode_decision(base + inc);
    }

    uint32_t cabac_decode_intra_suffix(h264_detail::CabacDecoder& cabac,
                                       size_t c_i4, size_t c_cbpl, size_t c_cbpc0,
                                       size_t c_cbpc1, size_t c_m1, size_t c_m0) const {
        if (!cabac.decode_decision(c_i4)) return 0; // I_NxN
        if (cabac.decode_terminate()) return 25;    // I_PCM
        const uint32_t cbp_l = static_cast<uint32_t>(cabac.decode_decision(c_cbpl));
        uint32_t cbp_c = 0;
        if (cabac.decode_decision(c_cbpc0)) {
            cbp_c = 1u + static_cast<uint32_t>(cabac.decode_decision(c_cbpc1));
        }
        const uint32_t m1 = static_cast<uint32_t>(cabac.decode_decision(c_m1));
        const uint32_t m0 = static_cast<uint32_t>(cabac.decode_decision(c_m0));
        return 1u + cbp_l * 12u + cbp_c * 4u + (m1 << 1) + m0;
    }

    uint32_t cabac_decode_mb_type(h264_detail::CabacDecoder& cabac, uint32_t slice_type,
                                  bool avail_a, const MbInfo* mb_a,
                                  bool avail_b, const MbInfo* mb_b) const {
        if (slice_type == 2 || slice_type == 4) { // I slice
            const size_t inc = (avail_a && mb_a->mb_type != 0 ? 1u : 0u) +
                               (avail_b && mb_b->mb_type != 0 ? 1u : 0u);
            return cabac_decode_intra_suffix(cabac, 3u + inc, 6u, 7u, 8u, 9u, 10u);
        }
        if (slice_type == 0 || slice_type == 3) { // P slice
            if (!cabac.decode_decision(14)) {
                if (!cabac.decode_decision(15)) {
                    return cabac.decode_decision(16) ? 3u : 0u; // P_8x8 : P_L0_16x16
                }
                return cabac.decode_decision(17) ? 1u : 2u; // P_L0_16x8 : P_L0_8x16
            }
            return 5u + cabac_decode_intra_suffix(cabac, 17u, 18u, 19u, 19u, 20u, 20u);
        }
        // B slice (Table 9-37)
        const size_t inc = (avail_a && !mb_a->is_skip && mb_a->mb_type != 0 ? 1u : 0u) +
                           (avail_b && !mb_b->is_skip && mb_b->mb_type != 0 ? 1u : 0u);
        if (!cabac.decode_decision(27u + inc)) return 0u; // B_Direct_16x16
        if (!cabac.decode_decision(30u)) {
            return cabac.decode_decision(32u) ? 2u : 1u; // B_L1_16x16 : B_L0_16x16
        }
        if (!cabac.decode_decision(31u)) {
            const uint32_t b3 = static_cast<uint32_t>(cabac.decode_decision(32u));
            const uint32_t b4 = static_cast<uint32_t>(cabac.decode_decision(32u));
            const uint32_t b5 = static_cast<uint32_t>(cabac.decode_decision(32u));
            return 3u + (b3 << 2) + (b4 << 1) + b5;
        }
        const uint32_t b3 = static_cast<uint32_t>(cabac.decode_decision(32u));
        const uint32_t b4 = static_cast<uint32_t>(cabac.decode_decision(32u));
        const uint32_t b5 = static_cast<uint32_t>(cabac.decode_decision(32u));
        const uint32_t p3 = (b3 << 2) | (b4 << 1) | b5;
        if (p3 == 5u) { // 111 101 -> Intra
            return 23u + cabac_decode_intra_suffix(cabac, 32u, 33u, 34u, 34u, 35u, 35u);
        }
        if (p3 == 6u) return 11u; // 111 110 -> B_L1_L0_8x16
        if (p3 == 7u) return 22u; // 111 111 -> B_8x8
        const uint32_t b6 = static_cast<uint32_t>(cabac.decode_decision(32u));
        return 12u + (p3 << 1) + b6;
    }

    uint32_t cabac_decode_sub_mb_type(h264_detail::CabacDecoder& cabac, uint32_t slice_type) const {
        if (slice_type == 0 || slice_type == 3) {
            if (cabac.decode_decision(21u)) return 0u;
            if (!cabac.decode_decision(22u)) return 1u;
            return cabac.decode_decision(23u) ? 2u : 3u;
        }
        if (!cabac.decode_decision(36u)) return 0u;
        if (!cabac.decode_decision(37u)) return cabac.decode_decision(39u) ? 2u : 1u;
        if (!cabac.decode_decision(38u)) {
            const uint32_t b3 = static_cast<uint32_t>(cabac.decode_decision(39u));
            const uint32_t b4 = static_cast<uint32_t>(cabac.decode_decision(39u));
            return 3u + (b3 << 1) + b4;
        }
        if (!cabac.decode_decision(39u)) {
            const uint32_t b4 = static_cast<uint32_t>(cabac.decode_decision(39u));
            const uint32_t b5 = static_cast<uint32_t>(cabac.decode_decision(39u));
            return 7u + (b4 << 1) + b5;
        }
        return cabac.decode_decision(39u) ? 12u : 11u;
    }

    uint8_t cabac_decode_cbp(h264_detail::CabacDecoder& cabac, uint32_t mbx, uint32_t mby,
                             uint32_t cur_slice_id) const {
        const uint32_t mb_idx = mby * sps_.mb_w + mbx;
        const bool avail_a = (mbx > 0 && mbs_[mb_idx - 1u].slice_id == cur_slice_id);
        const bool avail_b = (mby > 0 && mbs_[mb_idx - sps_.mb_w].slice_id == cur_slice_id);
        const MbInfo* ma = avail_a ? &mbs_[mb_idx - 1u] : nullptr;
        const MbInfo* mb = avail_b ? &mbs_[mb_idx - sps_.mb_w] : nullptr;

        uint8_t cbp_l = 0;
        for (int q = 0; q < 4; ++q) {
            const int qx = q & 1, qy = q >> 1;
            int cond_a = 0;
            if (qx == 1) {
                cond_a = ((cbp_l >> (qy * 2)) & 1) ? 0 : 1;
            } else if (avail_a) {
                cond_a = (ma->is_pcm || ((ma->cbp_luma >> (qy * 2 + 1)) & 1)) ? 0 : 1;
            }
            int cond_b = 0;
            if (qy == 1) {
                cond_b = ((cbp_l >> qx) & 1) ? 0 : 1;
            } else if (avail_b) {
                cond_b = (mb->is_pcm || ((mb->cbp_luma >> (2 + qx)) & 1)) ? 0 : 1;
            }
            if (cabac.decode_decision(73u + static_cast<size_t>(cond_a + 2 * cond_b))) {
                cbp_l |= static_cast<uint8_t>(1u << q);
            }
        }

        const int ca0 = (avail_a && (ma->is_pcm || ma->cbp_chroma > 0)) ? 1 : 0;
        const int cb0 = (avail_b && (mb->is_pcm || mb->cbp_chroma > 0)) ? 1 : 0;
        uint8_t cbp_c = 0;
        if (cabac.decode_decision(77u + static_cast<size_t>(ca0 + 2 * cb0))) {
            const int ca1 = (avail_a && (ma->is_pcm || ma->cbp_chroma == 2)) ? 1 : 0;
            const int cb1 = (avail_b && (mb->is_pcm || mb->cbp_chroma == 2)) ? 1 : 0;
            cbp_c = static_cast<uint8_t>(1 + cabac.decode_decision(81u + static_cast<size_t>(ca1 + 2 * cb1)));
        }
        return static_cast<uint8_t>(cbp_l | (cbp_c << 4));
    }

    int cabac_decode_qp_delta(h264_detail::CabacDecoder& cabac, int prev_qp_delta) const {
        if (!cabac.decode_decision(prev_qp_delta != 0 ? 61u : 60u)) return 0;
        int k = 1;
        if (cabac.decode_decision(62u)) {
            ++k;
            while (k < 104 && cabac.decode_decision(63u)) ++k;
        }
        return (k & 1) ? ((k + 1) >> 1) : -(k >> 1);
    }

    int cabac_decode_chroma_pred(h264_detail::CabacDecoder& cabac,
                                 bool avail_a, const MbInfo* mb_a,
                                 bool avail_b, const MbInfo* mb_b) const {
        const size_t inc = (avail_a && mb_a->is_intra && !mb_a->is_pcm && mb_a->chroma_pred_mode != 0 ? 1u : 0u) +
                           (avail_b && mb_b->is_intra && !mb_b->is_pcm && mb_b->chroma_pred_mode != 0 ? 1u : 0u);
        if (!cabac.decode_decision(64u + inc)) return 0;
        if (!cabac.decode_decision(67u)) return 1;
        return cabac.decode_decision(67u) ? 3 : 2;
    }

    int8_t cabac_decode_ref_idx(h264_detail::CabacDecoder& cabac, int bx, int by,
                                int list, uint32_t max_ref, uint32_t cur_slice_id) const {
        if (max_ref <= 1) return 0;
        const uint32_t bw4 = sps_.mb_w * 4u;
        int cond_a = 0, cond_b = 0;
        if (is_blk4_avail(bx - 1, by, cur_slice_id)) {
            const int8_t r = ref_idx_[list][static_cast<size_t>(by) * bw4 + static_cast<size_t>(bx - 1)];
            if (r > 0) cond_a = 1;
        }
        if (is_blk4_avail(bx, by - 1, cur_slice_id)) {
            const int8_t r = ref_idx_[list][static_cast<size_t>(by - 1) * bw4 + static_cast<size_t>(bx)];
            if (r > 0) cond_b = 1;
        }
        if (!cabac.decode_decision(54u + static_cast<size_t>(cond_a + 2 * cond_b))) return 0;
        int ref = 1;
        if (cabac.decode_decision(58u)) {
            ++ref;
            while (static_cast<uint32_t>(ref) + 1u < max_ref && cabac.decode_decision(59u)) ++ref;
        }
        return static_cast<int8_t>(std::min<uint32_t>(static_cast<uint32_t>(ref), max_ref - 1u));
    }

    int cabac_decode_mvd(h264_detail::CabacDecoder& cabac, int bx, int by,
                         int list, int comp, uint32_t cur_slice_id) const {
        const uint32_t bw4 = sps_.mb_w * 4u;
        const auto& grid = (comp == 0) ? mvd_x_[list] : mvd_y_[list];
        int abs_sum = 0;
        if (is_blk4_avail(bx - 1, by, cur_slice_id)) {
            abs_sum += std::abs(static_cast<int>(grid[static_cast<size_t>(by) * bw4 + static_cast<size_t>(bx - 1)]));
        }
        if (is_blk4_avail(bx, by - 1, cur_slice_id)) {
            abs_sum += std::abs(static_cast<int>(grid[static_cast<size_t>(by - 1) * bw4 + static_cast<size_t>(bx)]));
        }
        const size_t base = (comp == 0) ? 40u : 47u;
        const size_t inc0 = (abs_sum < 3) ? 0u : ((abs_sum <= 32) ? 1u : 2u);
        if (!cabac.decode_decision(base + inc0)) return 0;

        int abs_val = 1;
        static constexpr uint8_t kCtxMap[8] = {3, 4, 5, 6, 6, 6, 6, 6};
        for (int b = 0; b < 8; ++b) {
            if (!cabac.decode_decision(base + kCtxMap[b])) break;
            ++abs_val;
        }
        if (abs_val == 9) {
            int k = 3, suf = 0;
            while (cabac.decode_bypass() && k < 20) {
                suf += (1 << k);
                ++k;
            }
            int rem = 0;
            for (int j = 0; j < k; ++j) rem = (rem << 1) | cabac.decode_bypass();
            abs_val = 9 + suf + rem;
        }
        const int sign = cabac.decode_bypass();
        return sign ? -abs_val : abs_val;
    }

    // ========================================================================
    // Main Slice Decoder (CAVLC & CABAC, I / P / B Slices, 4x4 & 8x8)
    // ========================================================================

    bool decode_slice(const uint8_t* rbsp, size_t len, bool is_idr, bool is_ref) {
        if (len == 0) return false;
        h264_detail::BitReader br(rbsp, len);

        const uint32_t first_mb = br.read_ue();
        const uint32_t slice_type = br.read_ue() % 5u; // 0=P, 1=B, 2=I, 3=SP, 4=SI
        const uint32_t pps_id = br.read_ue();
        if (pps_id < 256 && pps_table_[pps_id].valid) pps_ = pps_table_[pps_id];
        if (!pps_.valid) return false;
        if (pps_.sps_id < 32 && sps_table_[pps_.sps_id].valid) {
            if (!sps_.valid || sps_.sps_id != pps_.sps_id) {
                sps_ = sps_table_[pps_.sps_id];
                allocate_frame_buffers(sps_);
            }
        }
        if (!sps_.valid) return false;

        const uint32_t frame_num = br.read(sps_.log2_max_frame_num);
        bool field_pic_flag = false;
        if (!sps_.frame_mbs_only) {
            field_pic_flag = br.read(1) != 0;
            if (field_pic_flag) (void)br.read(1); // bottom_field_flag
        }
        if (is_idr) (void)br.read_ue(); // idr_pic_id
        uint32_t poc_lsb = 0;
        if (sps_.poc_type == 0) {
            poc_lsb = br.read(sps_.log2_max_poc_lsb);
            if (pps_.bottom_field_pic_order && !field_pic_flag) (void)br.read_se();
        } else if (sps_.poc_type == 1 && !sps_.delta_pic_order_always_zero) {
            (void)br.read_se();
            if (pps_.bottom_field_pic_order && !field_pic_flag) (void)br.read_se();
        }
        if (pps_.redundant_pic_cnt_present) (void)br.read_ue();

        bool direct_spatial_mv_pred = true;
        if (slice_type == 1) direct_spatial_mv_pred = br.read(1) != 0;

        uint32_t num_ref_l0 = pps_.num_ref_l0_default;
        uint32_t num_ref_l1 = pps_.num_ref_l1_default;
        if (slice_type == 0 || slice_type == 1 || slice_type == 3) {
            if (br.read(1)) { // num_ref_idx_active_override_flag
                num_ref_l0 = std::clamp<uint32_t>(br.read_ue() + 1u, 1u, 32u);
                if (slice_type == 1) num_ref_l1 = std::clamp<uint32_t>(br.read_ue() + 1u, 1u, 32u);
            }
        }

        // ref_pic_list_modification
        std::vector<std::pair<uint32_t, uint32_t>> rplm_l0, rplm_l1;
        if (slice_type != 2 && slice_type != 4) {
            if (br.read(1)) {
                uint32_t op = 0;
                while ((op = br.read_ue()) != 3 && br.bits_left() > 0 && rplm_l0.size() < 32u) {
                    rplm_l0.emplace_back(op, br.read_ue());
                }
            }
        }
        if (slice_type == 1) {
            if (br.read(1)) {
                uint32_t op = 0;
                while ((op = br.read_ue()) != 3 && br.bits_left() > 0 && rplm_l1.size() < 32u) {
                    rplm_l1.emplace_back(op, br.read_ue());
                }
            }
        }

        // pred_weight_table (skip weights cleanly so bitstream stays synced)
        if ((pps_.weighted_pred && (slice_type == 0 || slice_type == 3)) ||
            (pps_.weighted_bipred_idc == 1 && slice_type == 1)) {
            (void)br.read_ue(); // luma_log2_weight_denom
            if (sps_.chroma_format_idc != 0) (void)br.read_ue();
            auto skip_weights = [&](uint32_t n) {
                for (uint32_t i = 0; i < n && br.bits_left() > 0; ++i) {
                    if (br.read(1)) { (void)br.read_se(); (void)br.read_se(); }
                    if (sps_.chroma_format_idc != 0 && br.read(1)) {
                        for (int c = 0; c < 2; ++c) { (void)br.read_se(); (void)br.read_se(); }
                    }
                }
            };
            skip_weights(num_ref_l0);
            if (slice_type == 1) skip_weights(num_ref_l1);
        }

        // dec_ref_pic_marking
        std::vector<std::pair<uint32_t, uint32_t>> mmco;
        if (is_ref) {
            if (is_idr) {
                (void)br.read(1); // no_output_of_prior_pics_flag
                (void)br.read(1); // long_term_reference_flag
            } else if (br.read(1)) {
                uint32_t op = 0;
                while ((op = br.read_ue()) != 0 && br.bits_left() > 0 && mmco.size() < 64u) {
                    uint32_t arg = 0;
                    if (op == 1 || op == 2 || op == 4 || op == 6) arg = br.read_ue();
                    else if (op == 3) { arg = br.read_ue(); (void)br.read_ue(); }
                    mmco.emplace_back(op, arg);
                }
            }
        }

        int cabac_init_idc = 0;
        if (pps_.cabac && slice_type != 2 && slice_type != 4) {
            cabac_init_idc = std::clamp<int>(static_cast<int>(br.read_ue()), 0, 2);
        }
        int qp = std::clamp(pps_.init_qp + br.read_se(), 0, 51);
        if (slice_type == 3 || slice_type == 4) {
            if (slice_type == 3) (void)br.read(1);
            (void)br.read_se();
        }
        uint32_t disable_deblock_idc = 0;
        int alpha_off = 0, beta_off = 0;
        if (pps_.deblock_ctrl) {
            disable_deblock_idc = br.read_ue();
            if (disable_deblock_idc != 1) {
                alpha_off = br.read_se() * 2;
                beta_off = br.read_se() * 2;
            }
        }

        // Build reference lists for this slice
        const int32_t cur_poc = compute_poc(frame_num, poc_lsb, is_idr, is_ref);
        std::vector<const DpbFrame*> list0, list1;
        if (slice_type != 2 && slice_type != 4) {
            build_ref_lists(slice_type, cur_poc, frame_num, num_ref_l0, num_ref_l1, list0, list1);
            apply_rplm(list0, frame_num, rplm_l0);
            if (slice_type == 1) apply_rplm(list1, frame_num, rplm_l1);
        }

        // Initialize CABAC engine & context tables after byte alignment
        h264_detail::CabacDecoder cabac;
        if (pps_.cabac) {
            br.byte_align();
            const size_t bpos = br.byte_pos();
            if (bpos >= len) return false;
            cabac.init_engine(rbsp + bpos, len - bpos);
            cabac.init_contexts(slice_type, cabac_init_idc, qp);
        }

        const uint32_t total_mbs = sps_.mb_w * sps_.mb_h;
        const uint32_t bw4 = sps_.mb_w * 4u;
        const uint32_t cw2 = sps_.mb_w * 2u;
        const ptrdiff_t ys = static_cast<ptrdiff_t>(y_stride_);
        const ptrdiff_t cs = static_cast<ptrdiff_t>(c_stride_);
        const uint32_t cur_slice_id = ++slice_counter_;
        if (first_mb == 0) {
            std::fill(mbs_.begin(), mbs_.end(), MbInfo{});
            std::fill(nz_y_.begin(), nz_y_.end(), 0);
            std::fill(nz_u_.begin(), nz_u_.end(), 0);
            std::fill(nz_v_.begin(), nz_v_.end(), 0);
            std::fill(cbf_y_.begin(), cbf_y_.end(), 0);
            std::fill(cbf_u_.begin(), cbf_u_.end(), 0);
            std::fill(cbf_v_.begin(), cbf_v_.end(), 0);
            std::fill(intra_mode_.begin(), intra_mode_.end(), -1);
            for (int l = 0; l < 2; ++l) {
                std::fill(mv_x_[l].begin(), mv_x_[l].end(), 0);
                std::fill(mv_y_[l].begin(), mv_y_[l].end(), 0);
                std::fill(mvd_x_[l].begin(), mvd_x_[l].end(), 0);
                std::fill(mvd_y_[l].begin(), mvd_y_[l].end(), 0);
                std::fill(ref_idx_[l].begin(), ref_idx_[l].end(), -1);
            }
        }

        // Helpers for CAVLC nC and CABAC cbf neighbor derivation
        auto get_nc_y = [&](uint32_t bx, uint32_t by) -> int {
            const bool hl = is_blk4_avail(static_cast<int>(bx) - 1, static_cast<int>(by), cur_slice_id);
            const bool ht = is_blk4_avail(static_cast<int>(bx), static_cast<int>(by) - 1, cur_slice_id);
            const int nl = hl ? nz_y_[static_cast<size_t>(by) * bw4 + (bx - 1u)] : 0;
            const int nt = ht ? nz_y_[static_cast<size_t>(by - 1u) * bw4 + bx] : 0;
            if (hl && ht) return (nl + nt + 1) >> 1;
            return hl ? nl : (ht ? nt : 0);
        };
        auto get_nc_c = [&](const std::vector<uint8_t>& nz, uint32_t bx, uint32_t by) -> int {
            const bool hl = (bx > 0) && (mbs_[(by >> 1) * sps_.mb_w + ((bx - 1u) >> 1)].slice_id == cur_slice_id);
            const bool ht = (by > 0) && (mbs_[((by - 1u) >> 1) * sps_.mb_w + (bx >> 1)].slice_id == cur_slice_id);
            const int nl = hl ? nz[static_cast<size_t>(by) * cw2 + (bx - 1u)] : 0;
            const int nt = ht ? nz[static_cast<size_t>(by - 1u) * cw2 + bx] : 0;
            if (hl && ht) return (nl + nt + 1) >> 1;
            return hl ? nl : (ht ? nt : 0);
        };

        auto cbf_cond_y = [&](uint32_t bx, uint32_t by, bool cur_intra, int& ca, int& cb) {
            const int def = cur_intra ? 1 : 0;
            if (is_blk4_avail(static_cast<int>(bx) - 1, static_cast<int>(by), cur_slice_id)) {
                const MbInfo& ma = mbs_[(by >> 2) * sps_.mb_w + ((bx - 1u) >> 2)];
                ca = ma.is_pcm ? 1 : static_cast<int>(cbf_y_[static_cast<size_t>(by) * bw4 + (bx - 1u)]);
            } else ca = def;
            if (is_blk4_avail(static_cast<int>(bx), static_cast<int>(by) - 1, cur_slice_id)) {
                const MbInfo& mb = mbs_[((by - 1u) >> 2) * sps_.mb_w + (bx >> 2)];
                cb = mb.is_pcm ? 1 : static_cast<int>(cbf_y_[static_cast<size_t>(by - 1u) * bw4 + bx]);
            } else cb = def;
        };
        auto cbf_cond_c = [&](const std::vector<uint8_t>& cbf, uint32_t bx, uint32_t by, bool cur_intra, int& ca, int& cb) {
            const int def = cur_intra ? 1 : 0;
            if (bx > 0 && mbs_[(by >> 1) * sps_.mb_w + ((bx - 1u) >> 1)].slice_id == cur_slice_id) {
                const MbInfo& ma = mbs_[(by >> 1) * sps_.mb_w + ((bx - 1u) >> 1)];
                ca = ma.is_pcm ? 1 : static_cast<int>(cbf[static_cast<size_t>(by) * cw2 + (bx - 1u)]);
            } else ca = def;
            if (by > 0 && mbs_[((by - 1u) >> 1) * sps_.mb_w + (bx >> 1)].slice_id == cur_slice_id) {
                const MbInfo& mb = mbs_[((by - 1u) >> 1) * sps_.mb_w + (bx >> 1)];
                cb = mb.is_pcm ? 1 : static_cast<int>(cbf[static_cast<size_t>(by - 1u) * cw2 + bx]);
            } else cb = def;
        };

        auto decode_luma_8x8_residual = [&](uint32_t mbx, uint32_t mby, int cbp_l, int cur_qp, bool is_intra) {
            const uint8_t* w8 = pps_.scaling.s8[is_intra ? 0 : 1];
            for (int q = 0; q < 4; ++q) {
                const uint32_t qx = static_cast<uint32_t>(q & 1) * 2u;
                const uint32_t qy = static_cast<uint32_t>(q >> 1) * 2u;
                if (!(cbp_l & (1 << q))) continue;
                int32_t blk8[64]{};
                int total_nz = 0;
                if (pps_.cabac) {
                    int16_t raw[64]{};
                    uint8_t dummy_cbf = 0;
                    total_nz = cabac.decode_residual_block(5, 64, 0, 0, raw, dummy_cbf);
                    for (int k = 0; k < 64; ++k) blk8[h264_detail::kZigzag8x8[k]] = raw[k];
                } else {
                    for (int sub = 0; sub < 4; ++sub) {
                        const uint32_t bx = mbx * 4u + qx + static_cast<uint32_t>(sub & 1);
                        const uint32_t by = mby * 4u + qy + static_cast<uint32_t>(sub >> 1);
                        int16_t raw[16]{};
                        int nc = h264_detail::decode_cavlc_block(br, get_nc_y(bx, by), 16, raw);
                        nz_y_[static_cast<size_t>(by) * bw4 + bx] = static_cast<uint8_t>(nc);
                        cbf_y_[static_cast<size_t>(by) * bw4 + bx] = nc > 0 ? 1 : 0;
                        total_nz += nc;
                        for (int k = 0; k < 16; ++k) {
                            blk8[h264_detail::kZigzag8x8[k * 4 + sub]] = raw[k];
                        }
                    }
                }
                if (pps_.cabac) {
                    const uint8_t nz_mark = (total_nz > 0) ? 1 : 0;
                    for (uint32_t dy = 0; dy < 2; ++dy) {
                        for (uint32_t dx = 0; dx < 2; ++dx) {
                            const size_t idx = static_cast<size_t>(mby * 4u + qy + dy) * bw4 + (mbx * 4u + qx + dx);
                            nz_y_[idx] = nz_mark;
                            cbf_y_[idx] = nz_mark;
                        }
                    }
                }
                if (total_nz > 0) {
                    h264_detail::dequant_8x8(blk8, cur_qp, w8);
                    uint8_t* dst = cur_y_.data() +
                                   static_cast<ptrdiff_t>((mby * 4u + qy) * 4u) * ys +
                                   static_cast<ptrdiff_t>((mbx * 4u + qx) * 4u);
                    h264_detail::idct8x8_add(dst, ys, blk8);
                }
            }
        };

        auto decode_luma_4x4_residual = [&](uint32_t mbx, uint32_t mby, int cbp_l, int cur_qp, bool is_intra) {
            const uint8_t* w4 = pps_.scaling.s4[is_intra ? 0 : 3];
            for (int b = 0; b < 16; ++b) {
                if (!(cbp_l & (1 << (b >> 2)))) continue;
                const uint32_t bx = mbx * 4u + h264_detail::kBlkX[b];
                const uint32_t by = mby * 4u + h264_detail::kBlkY[b];
                const size_t idx = static_cast<size_t>(by) * bw4 + bx;
                int16_t raw[16]{};
                int nc = 0;
                if (pps_.cabac) {
                    int ca = 0, cb = 0;
                    cbf_cond_y(bx, by, is_intra, ca, cb);
                    uint8_t cbf = 0;
                    nc = cabac.decode_residual_block(2, 16, ca, cb, raw, cbf);
                    cbf_y_[idx] = cbf;
                } else {
                    nc = h264_detail::decode_cavlc_block(br, get_nc_y(bx, by), 16, raw);
                    cbf_y_[idx] = nc > 0 ? 1 : 0;
                }
                nz_y_[idx] = static_cast<uint8_t>(nc);
                if (nc > 0) {
                    int16_t blk[16]{};
                    for (int k = 0; k < 16; ++k) blk[h264_detail::kZigzag4x4[k]] = raw[k];
                    h264_detail::dequant_4x4(blk, cur_qp, false, w4);
                    uint8_t* dst = cur_y_.data() + static_cast<ptrdiff_t>(by * 4u) * ys + static_cast<ptrdiff_t>(bx * 4u);
                    dsp_ops().idct4x4_add(dst, static_cast<int>(y_stride_), blk);
                }
            }
        };

        auto decode_chroma_residual = [&](uint32_t mbx, uint32_t mby, int cbp_c, int cur_qp, bool is_intra) {
            if (cbp_c == 0) return;
            const uint32_t mb_idx = mby * sps_.mb_w + mbx;
            const int qpc_u = h264_detail::kChromaQp[std::clamp(cur_qp + pps_.chroma_qp_off, 0, 51)];
            const int qpc_v = h264_detail::kChromaQp[std::clamp(cur_qp + pps_.second_chroma_qp_off, 0, 51)];
            const uint8_t* w4_u = pps_.scaling.s4[is_intra ? 1 : 4];
            const uint8_t* w4_v = pps_.scaling.s4[is_intra ? 2 : 5];

            int16_t dc_u[4]{}, dc_v[4]{};
            if (pps_.cabac) {
                const bool avail_a = (mbx > 0 && mbs_[mb_idx - 1u].slice_id == cur_slice_id);
                const bool avail_b = (mby > 0 && mbs_[mb_idx - sps_.mb_w].slice_id == cur_slice_id);
                const int def = is_intra ? 1 : 0;
                const int cau = avail_a ? (mbs_[mb_idx - 1u].is_pcm ? 1 : mbs_[mb_idx - 1u].cbf_dc_u) : def;
                const int cbu = avail_b ? (mbs_[mb_idx - sps_.mb_w].is_pcm ? 1 : mbs_[mb_idx - sps_.mb_w].cbf_dc_u) : def;
                const int cav = avail_a ? (mbs_[mb_idx - 1u].is_pcm ? 1 : mbs_[mb_idx - 1u].cbf_dc_v) : def;
                const int cbv = avail_b ? (mbs_[mb_idx - sps_.mb_w].is_pcm ? 1 : mbs_[mb_idx - sps_.mb_w].cbf_dc_v) : def;
                cabac.decode_residual_block(3, 4, cau, cbu, dc_u, mbs_[mb_idx].cbf_dc_u);
                cabac.decode_residual_block(3, 4, cav, cbv, dc_v, mbs_[mb_idx].cbf_dc_v);
            } else {
                int ncu = h264_detail::decode_cavlc_block(br, -1, 4, dc_u);
                int ncv = h264_detail::decode_cavlc_block(br, -1, 4, dc_v);
                mbs_[mb_idx].cbf_dc_u = ncu > 0 ? 1 : 0;
                mbs_[mb_idx].cbf_dc_v = ncv > 0 ? 1 : 0;
            }
            h264_detail::hadamard_2x2(dc_u, qpc_u, w4_u[0]);
            h264_detail::hadamard_2x2(dc_v, qpc_v, w4_v[0]);

            auto do_plane = [&](std::vector<uint8_t>& plane, std::vector<uint8_t>& nz,
                                std::vector<uint8_t>& cbf, const int16_t dc[4],
                                int qpc, const uint8_t* w4) {
                for (int b = 0; b < 4; ++b) {
                    const uint32_t bx = mbx * 2u + static_cast<uint32_t>(b & 1);
                    const uint32_t by = mby * 2u + static_cast<uint32_t>(b >> 1);
                    const size_t idx = static_cast<size_t>(by) * cw2 + bx;
                    int16_t ac[15]{};
                    int nc = 0;
                    if (cbp_c == 2) {
                        if (pps_.cabac) {
                            int ca = 0, cb = 0;
                            cbf_cond_c(cbf, bx, by, is_intra, ca, cb);
                            uint8_t cf = 0;
                            nc = cabac.decode_residual_block(4, 15, ca, cb, ac, cf);
                            cbf[idx] = cf;
                        } else {
                            nc = h264_detail::decode_cavlc_block(br, get_nc_c(nz, bx, by), 15, ac);
                            cbf[idx] = nc > 0 ? 1 : 0;
                        }
                    }
                    nz[idx] = static_cast<uint8_t>(nc);
                    if (nc > 0 || dc[b] != 0) {
                        int16_t blk[16]{};
                        blk[0] = dc[b];
                        for (int k = 0; k < 15; ++k) blk[h264_detail::kZigzag4x4[k + 1]] = ac[k];
                        h264_detail::dequant_4x4(blk, qpc, true, w4);
                        uint8_t* dst = plane.data() + static_cast<ptrdiff_t>(by * 4u) * cs + static_cast<ptrdiff_t>(bx * 4u);
                        dsp_ops().idct4x4_add(dst, static_cast<int>(c_stride_), blk);
                    }
                }
            };
            do_plane(cur_u_, nz_u_, cbf_u_, dc_u, qpc_u, w4_u);
            do_plane(cur_v_, nz_v_, cbf_v_, dc_v, qpc_v, w4_v);
        };

        // Helper to write MV/ref/MVD into a 4x4 grid rectangle
        auto fill_motion = [&](int bx, int by, int pw4, int ph4, int list,
                               int8_t ref, int mx, int my, int dx, int dy) {
            for (int r = 0; r < ph4; ++r) {
                for (int c = 0; c < pw4; ++c) {
                    const size_t idx = static_cast<size_t>(by + r) * bw4 + static_cast<size_t>(bx + c);
                    ref_idx_[list][idx] = ref;
                    mv_x_[list][idx] = static_cast<int16_t>(std::clamp(mx, -32768, 32767));
                    mv_y_[list][idx] = static_cast<int16_t>(std::clamp(my, -32768, 32767));
                    mvd_x_[list][idx] = static_cast<int16_t>(std::clamp(dx, -32768, 32767));
                    mvd_y_[list][idx] = static_cast<int16_t>(std::clamp(dy, -32768, 32767));
                }
            }
        };

        auto set_mb_intra_modes_dc = [&](uint32_t mbx, uint32_t mby) {
            for (uint32_t dy = 0; dy < 4; ++dy)
                for (uint32_t dx = 0; dx < 4; ++dx)
                    intra_mode_[static_cast<size_t>(mby * 4u + dy) * bw4 + (mbx * 4u + dx)] = 2;
        };

        auto ref_from_list = [](const std::vector<const DpbFrame*>& list, int8_t r) -> const DpbFrame* {
            if (r < 0 || list.empty()) return nullptr;
            const size_t idx = std::min<size_t>(static_cast<size_t>(r), list.size() - 1u);
            return list[idx];
        };

        auto decode_ref_idx_syntax = [&](int bx, int by, int list, uint32_t max_ref) -> int8_t {
            if (max_ref <= 1) return 0;
            if (pps_.cabac) return cabac_decode_ref_idx(cabac, bx, by, list, max_ref, cur_slice_id);
            if (max_ref == 2) return static_cast<int8_t>(1u - br.read(1)); // te(v) with range 1
            return static_cast<int8_t>(std::min<uint32_t>(br.read_ue(), max_ref - 1u));
        };

        auto decode_mvd_syntax = [&](int bx, int by, int list, int comp) -> int {
            if (pps_.cabac) return cabac_decode_mvd(cabac, bx, by, list, comp, cur_slice_id);
            return br.read_se();
        };

        auto handle_skip_mb = [&](uint32_t mb_idx) {
            const uint32_t mbx = mb_idx % sps_.mb_w;
            const uint32_t mby = mb_idx / sps_.mb_w;
            MbInfo& mb = mbs_[mb_idx];
            mb = MbInfo{};
            mb.is_skip = 1;
            mb.qp = static_cast<uint8_t>(qp);
            mb.slice_id = cur_slice_id;
            set_mb_intra_modes_dc(mbx, mby);

            const int bx = static_cast<int>(mbx * 4u);
            const int by = static_cast<int>(mby * 4u);
            if (slice_type == 0 || slice_type == 3) { // P_Skip
                int mx = 0, my = 0;
                predict_mv_pskip(bx, by, cur_slice_id, mx, my);
                const int8_t r0 = list0.empty() ? static_cast<int8_t>(-1) : static_cast<int8_t>(0);
                fill_motion(bx, by, 4, 4, 0, r0, mx, my, 0, 0);
                fill_motion(bx, by, 4, 4, 1, -1, 0, 0, 0, 0);
                mc_block(mbx * 16u, mby * 16u, 16, 16, ref_from_list(list0, r0), mx, my, nullptr, 0, 0);
            } else { // B_Skip
                for (int q = 0; q < 4; ++q) {
                    const int qx = bx + (q & 1) * 2;
                    const int qy = by + (q >> 1) * 2;
                    int8_t r0 = -1, r1 = -1;
                    int mx0 = 0, my0 = 0, mx1 = 0, my1 = 0;
                    derive_b_direct(qx, qy, 2, 2, direct_spatial_mv_pred, cur_slice_id, cur_poc,
                                    list0, list1, r0, mx0, my0, r1, mx1, my1);
                    fill_motion(qx, qy, 2, 2, 0, r0, mx0, my0, 0, 0);
                    fill_motion(qx, qy, 2, 2, 1, r1, mx1, my1, 0, 0);
                    mc_block(static_cast<uint32_t>(qx * 4), static_cast<uint32_t>(qy * 4), 8, 8,
                             ref_from_list(list0, r0), mx0, my0,
                             ref_from_list(list1, r1), mx1, my1);
                }
            }
        };

        int prev_qp_delta = 0;
        uint32_t mb_idx = first_mb;

        while (mb_idx < total_mbs) {
            if (!pps_.cabac && br.bits_left() == 0) break;
            if (pps_.cabac && cabac.eof()) break;

            // Handle skipped macroblocks (CAVLC mb_skip_run / CABAC mb_skip_flag)
            if (slice_type == 0 || slice_type == 1 || slice_type == 3) {
                if (!pps_.cabac) {
                    uint32_t skip = br.read_ue();
                    while (skip-- > 0 && mb_idx < total_mbs) {
                        handle_skip_mb(mb_idx);
                        prev_qp_delta = 0;
                        ++mb_idx;
                    }
                    if (mb_idx >= total_mbs || !br.more_rbsp_data()) break;
                } else {
                    const uint32_t mbx = mb_idx % sps_.mb_w;
                    const uint32_t mby = mb_idx / sps_.mb_w;
                    const bool avail_a = (mbx > 0 && mbs_[mb_idx - 1u].slice_id == cur_slice_id);
                    const bool avail_b = (mby > 0 && mbs_[mb_idx - sps_.mb_w].slice_id == cur_slice_id);
                    if (cabac_decode_mb_skip(cabac, slice_type, avail_a, avail_a ? &mbs_[mb_idx - 1u] : nullptr,
                                             avail_b, avail_b ? &mbs_[mb_idx - sps_.mb_w] : nullptr)) {
                        handle_skip_mb(mb_idx);
                        prev_qp_delta = 0;
                        ++mb_idx;
                        if (cabac.decode_terminate()) break;
                        continue;
                    }
                }
            }

            const uint32_t mbx = mb_idx % sps_.mb_w;
            const uint32_t mby = mb_idx / sps_.mb_w;
            const bool avail_a = (mbx > 0 && mbs_[mb_idx - 1u].slice_id == cur_slice_id);
            const bool avail_b = (mby > 0 && mbs_[mb_idx - sps_.mb_w].slice_id == cur_slice_id);
            const MbInfo* ma = avail_a ? &mbs_[mb_idx - 1u] : nullptr;
            const MbInfo* mb_top = avail_b ? &mbs_[mb_idx - sps_.mb_w] : nullptr;

            const uint32_t raw_type = pps_.cabac
                ? cabac_decode_mb_type(cabac, slice_type, avail_a, ma, avail_b, mb_top)
                : br.read_ue();

            MbInfo& mb = mbs_[mb_idx];
            mb = MbInfo{};
            mb.mb_type = static_cast<uint8_t>(std::min<uint32_t>(raw_type, 255u));
            mb.qp = static_cast<uint8_t>(qp);
            mb.slice_id = cur_slice_id;

            const bool is_intra = (slice_type == 2 || slice_type == 4) ||
                                  ((slice_type == 0 || slice_type == 3) && raw_type >= 5u) ||
                                  (slice_type == 1 && raw_type >= 23u);
            const uint32_t itype = (slice_type == 2 || slice_type == 4) ? raw_type
                                 : ((slice_type == 0 || slice_type == 3) ? (raw_type >= 5u ? raw_type - 5u : 0u)
                                                                         : (raw_type >= 23u ? raw_type - 23u : 0u));

            if (is_intra) {
                mb.is_intra = 1;
                fill_motion(static_cast<int>(mbx * 4u), static_cast<int>(mby * 4u), 4, 4, 0, -1, 0, 0, 0, 0);
                fill_motion(static_cast<int>(mbx * 4u), static_cast<int>(mby * 4u), 4, 4, 1, -1, 0, 0, 0, 0);

                if (itype == 25u) { // I_PCM
                    mb.is_pcm = 1;
                    mb.qp = 0;
                    mb.cbp_luma = 15;
                    mb.cbp_chroma = 2;
                    prev_qp_delta = 0;
                    set_mb_intra_modes_dc(mbx, mby);
                    for (uint32_t dy = 0; dy < 4; ++dy)
                        for (uint32_t dx = 0; dx < 4; ++dx) {
                            const size_t idx = static_cast<size_t>(mby * 4u + dy) * bw4 + (mbx * 4u + dx);
                            nz_y_[idx] = 16;
                            cbf_y_[idx] = 1;
                        }
                    for (uint32_t dy = 0; dy < 2; ++dy)
                        for (uint32_t dx = 0; dx < 2; ++dx) {
                            const size_t idx = static_cast<size_t>(mby * 2u + dy) * cw2 + (mbx * 2u + dx);
                            nz_u_[idx] = nz_v_[idx] = 16;
                            cbf_u_[idx] = cbf_v_[idx] = 1;
                        }
                    if (!pps_.cabac) {
                        br.byte_align();
                        for (ptrdiff_t y = 0; y < 16; ++y)
                            for (ptrdiff_t x = 0; x < 16; ++x)
                                cur_y_[(static_cast<ptrdiff_t>(mby * 16u) + y) * ys + static_cast<ptrdiff_t>(mbx * 16u) + x] = static_cast<uint8_t>(br.read(8));
                        for (ptrdiff_t y = 0; y < 8; ++y)
                            for (ptrdiff_t x = 0; x < 8; ++x)
                                cur_u_[(static_cast<ptrdiff_t>(mby * 8u) + y) * cs + static_cast<ptrdiff_t>(mbx * 8u) + x] = static_cast<uint8_t>(br.read(8));
                        for (ptrdiff_t y = 0; y < 8; ++y)
                            for (ptrdiff_t x = 0; x < 8; ++x)
                                cur_v_[(static_cast<ptrdiff_t>(mby * 8u) + y) * cs + static_cast<ptrdiff_t>(mbx * 8u) + x] = static_cast<uint8_t>(br.read(8));
                    } else {
                        const size_t pcm_off = br.byte_pos() + cabac.pcm_byte_offset();
                        const uint8_t* p = rbsp + std::min(pcm_off, len);
                        size_t rem = (pcm_off < len) ? (len - pcm_off) : 0u;
                        auto rd_pcm = [&]() -> uint8_t { if (rem == 0) return 0; --rem; return *p++; };
                        for (ptrdiff_t y = 0; y < 16; ++y)
                            for (ptrdiff_t x = 0; x < 16; ++x)
                                cur_y_[(static_cast<ptrdiff_t>(mby * 16u) + y) * ys + static_cast<ptrdiff_t>(mbx * 16u) + x] = rd_pcm();
                        for (ptrdiff_t y = 0; y < 8; ++y)
                            for (ptrdiff_t x = 0; x < 8; ++x)
                                cur_u_[(static_cast<ptrdiff_t>(mby * 8u) + y) * cs + static_cast<ptrdiff_t>(mbx * 8u) + x] = rd_pcm();
                        for (ptrdiff_t y = 0; y < 8; ++y)
                            for (ptrdiff_t x = 0; x < 8; ++x)
                                cur_v_[(static_cast<ptrdiff_t>(mby * 8u) + y) * cs + static_cast<ptrdiff_t>(mbx * 8u) + x] = rd_pcm();
                        // Re-initialize CABAC decoding engine right after I_PCM payload (§9.3.1.2)
                        cabac.init_engine(p, rem);
                    }
                } else if (itype == 0u) { // I_4x4 or I_8x8
                    bool use_8x8 = false;
                    if (pps_.transform_8x8_mode) {
                        if (pps_.cabac) {
                            const size_t inc = (avail_a && ma->transform_8x8 ? 1u : 0u) +
                                               (avail_b && mb_top->transform_8x8 ? 1u : 0u);
                            use_8x8 = cabac.decode_decision(399u + inc) != 0;
                        } else {
                            use_8x8 = br.read(1) != 0;
                        }
                    }
                    mb.transform_8x8 = use_8x8 ? 1 : 0;

                    auto derive_mpm = [&](uint32_t bx, uint32_t by) -> int {
                        const bool hl = is_blk4_avail(static_cast<int>(bx) - 1, static_cast<int>(by), cur_slice_id);
                        const bool ht = is_blk4_avail(static_cast<int>(bx), static_cast<int>(by) - 1, cur_slice_id);
                        if (!hl || !ht) return 2;
                        const int ml = intra_mode_[static_cast<size_t>(by) * bw4 + (bx - 1u)];
                        const int mt = intra_mode_[static_cast<size_t>(by - 1u) * bw4 + bx];
                        if (ml < 0 || mt < 0) return 2;
                        return std::min(ml, mt);
                    };

                    auto read_intra_mode = [&](uint32_t bx, uint32_t by) -> int {
                        const int mpm = derive_mpm(bx, by);
                        bool prev_flag = pps_.cabac ? (cabac.decode_decision(68u) != 0) : (br.read(1) != 0);
                        if (prev_flag) return mpm;
                        int rem = 0;
                        if (pps_.cabac) {
                            rem = cabac.decode_decision(69u) |
                                 (cabac.decode_decision(69u) << 1) |
                                 (cabac.decode_decision(69u) << 2);
                        } else {
                            rem = static_cast<int>(br.read(3));
                        }
                        return (rem < mpm) ? rem : (rem + 1);
                    };

                    int modes4[16]{};
                    int modes8[4]{};
                    if (use_8x8) {
                        for (int q = 0; q < 4; ++q) {
                            const uint32_t bx = mbx * 4u + static_cast<uint32_t>(q & 1) * 2u;
                            const uint32_t by = mby * 4u + static_cast<uint32_t>(q >> 1) * 2u;
                            modes8[q] = read_intra_mode(bx, by);
                            for (uint32_t dy = 0; dy < 2; ++dy)
                                for (uint32_t dx = 0; dx < 2; ++dx)
                                    intra_mode_[static_cast<size_t>(by + dy) * bw4 + (bx + dx)] = static_cast<int8_t>(modes8[q]);
                        }
                    } else {
                        for (int b = 0; b < 16; ++b) {
                            const uint32_t bx = mbx * 4u + h264_detail::kBlkX[b];
                            const uint32_t by = mby * 4u + h264_detail::kBlkY[b];
                            modes4[b] = read_intra_mode(bx, by);
                            intra_mode_[static_cast<size_t>(by) * bw4 + bx] = static_cast<int8_t>(modes4[b]);
                        }
                    }

                    const int chroma_mode = pps_.cabac
                        ? cabac_decode_chroma_pred(cabac, avail_a, ma, avail_b, mb_top)
                        : static_cast<int>(br.read_ue());
                    mb.chroma_pred_mode = static_cast<uint8_t>(std::clamp(chroma_mode, 0, 3));

                    uint8_t cbp = 0;
                    if (pps_.cabac) {
                        cbp = cabac_decode_cbp(cabac, mbx, mby, cur_slice_id);
                    } else {
                        uint32_t cbp_idx = br.read_ue();
                        cbp = (cbp_idx < 48u) ? h264_detail::kCbpIntra4x4[cbp_idx] : 0u;
                    }
                    const int cbp_l = cbp & 15;
                    const int cbp_c = cbp >> 4;
                    mb.cbp_luma = static_cast<uint8_t>(cbp_l);
                    mb.cbp_chroma = static_cast<uint8_t>(cbp_c);

                    if (cbp_l > 0 || cbp_c > 0) {
                        const int dq = pps_.cabac ? cabac_decode_qp_delta(cabac, prev_qp_delta) : br.read_se();
                        prev_qp_delta = dq;
                        qp = ((qp + dq) % 52 + 52) % 52;
                    } else {
                        prev_qp_delta = 0;
                    }
                    mb.qp = static_cast<uint8_t>(qp);

                    // Predict and add luma residual (per-block so subsequent intra blocks see reconstructed pixels!)
                    if (use_8x8) {
                        const uint8_t* w8 = pps_.scaling.s8[0];
                        for (int q = 0; q < 4; ++q) {
                            const uint32_t qx = static_cast<uint32_t>(q & 1) * 2u;
                            const uint32_t qy = static_cast<uint32_t>(q >> 1) * 2u;
                            const uint32_t bx = mbx * 4u + qx;
                            const uint32_t by = mby * 4u + qy;
                            const bool hl = is_blk4_avail(static_cast<int>(bx) - 1, static_cast<int>(by), cur_slice_id);
                            const bool ht = is_blk4_avail(static_cast<int>(bx), static_cast<int>(by) - 1, cur_slice_id);
                            const bool htl = is_blk4_avail(static_cast<int>(bx) - 1, static_cast<int>(by) - 1, cur_slice_id);
                            bool htr = false;
                            if (q == 0) htr = ht;
                            else if (q == 1) htr = is_blk4_avail(static_cast<int>(bx) + 2, static_cast<int>(by) - 1, cur_slice_id);
                            else if (q == 2) htr = true;
                            else htr = false;

                            pred_i8x8(bx * 4u, by * 4u, modes8[q], hl, ht, htr, htl);
                            if (cbp_l & (1 << q)) {
                                int32_t blk8[64]{};
                                int total_nz = 0;
                                if (pps_.cabac) {
                                    int16_t raw[64]{};
                                    uint8_t d_cbf = 0;
                                    total_nz = cabac.decode_residual_block(5, 64, 0, 0, raw, d_cbf);
                                    for (int k = 0; k < 64; ++k) blk8[h264_detail::kZigzag8x8[k]] = raw[k];
                                    const uint8_t m = total_nz > 0 ? 1 : 0;
                                    for (uint32_t dy = 0; dy < 2; ++dy)
                                        for (uint32_t dx = 0; dx < 2; ++dx) {
                                            nz_y_[static_cast<size_t>(by + dy) * bw4 + (bx + dx)] = m;
                                            cbf_y_[static_cast<size_t>(by + dy) * bw4 + (bx + dx)] = m;
                                        }
                                } else {
                                    for (int sub = 0; sub < 4; ++sub) {
                                        const uint32_t sbx = bx + static_cast<uint32_t>(sub & 1);
                                        const uint32_t sby = by + static_cast<uint32_t>(sub >> 1);
                                        int16_t raw[16]{};
                                        int nc = h264_detail::decode_cavlc_block(br, get_nc_y(sbx, sby), 16, raw);
                                        nz_y_[static_cast<size_t>(sby) * bw4 + sbx] = static_cast<uint8_t>(nc);
                                        cbf_y_[static_cast<size_t>(sby) * bw4 + sbx] = nc > 0 ? 1 : 0;
                                        total_nz += nc;
                                        for (int k = 0; k < 16; ++k) blk8[h264_detail::kZigzag8x8[k * 4 + sub]] = raw[k];
                                    }
                                }
                                if (total_nz > 0) {
                                    h264_detail::dequant_8x8(blk8, qp, w8);
                                    uint8_t* dst = cur_y_.data() + static_cast<ptrdiff_t>(by * 4u) * ys + static_cast<ptrdiff_t>(bx * 4u);
                                    h264_detail::idct8x8_add(dst, ys, blk8);
                                }
                            }
                        }
                    } else {
                        const uint8_t* w4 = pps_.scaling.s4[0];
                        for (int b = 0; b < 16; ++b) {
                            const uint32_t bx = mbx * 4u + h264_detail::kBlkX[b];
                            const uint32_t by = mby * 4u + h264_detail::kBlkY[b];
                            const bool hl = is_blk4_avail(static_cast<int>(bx) - 1, static_cast<int>(by), cur_slice_id);
                            const bool ht = is_blk4_avail(static_cast<int>(bx), static_cast<int>(by) - 1, cur_slice_id);
                            const bool htl = is_blk4_avail(static_cast<int>(bx) - 1, static_cast<int>(by) - 1, cur_slice_id);
                            bool htr = false;
                            if (b != 3 && b != 7 && b != 11 && b != 13 && b != 15) {
                                htr = is_blk4_avail(static_cast<int>(bx) + 1, static_cast<int>(by) - 1, cur_slice_id);
                            }

                            pred_i4x4(bx * 4u, by * 4u, modes4[b], hl, ht, htr, htl);
                            if (cbp_l & (1 << (b >> 2))) {
                                const size_t idx = static_cast<size_t>(by) * bw4 + bx;
                                int16_t raw[16]{};
                                int nc = 0;
                                if (pps_.cabac) {
                                    int ca = 0, cb = 0;
                                    cbf_cond_y(bx, by, true, ca, cb);
                                    uint8_t cf = 0;
                                    nc = cabac.decode_residual_block(2, 16, ca, cb, raw, cf);
                                    cbf_y_[idx] = cf;
                                } else {
                                    nc = h264_detail::decode_cavlc_block(br, get_nc_y(bx, by), 16, raw);
                                    cbf_y_[idx] = nc > 0 ? 1 : 0;
                                }
                                nz_y_[idx] = static_cast<uint8_t>(nc);
                                if (nc > 0) {
                                    int16_t blk[16]{};
                                    for (int k = 0; k < 16; ++k) blk[h264_detail::kZigzag4x4[k]] = raw[k];
                                    h264_detail::dequant_4x4(blk, qp, false, w4);
                                    uint8_t* dst = cur_y_.data() + static_cast<ptrdiff_t>(by * 4u) * ys + static_cast<ptrdiff_t>(bx * 4u);
                                    dsp_ops().idct4x4_add(dst, static_cast<int>(y_stride_), blk);
                                }
                            }
                        }
                    }

                    pred_chroma8x8(cur_u_, mbx, mby, chroma_mode, avail_a, avail_b);
                    pred_chroma8x8(cur_v_, mbx, mby, chroma_mode, avail_a, avail_b);
                    decode_chroma_residual(mbx, mby, cbp_c, qp, true);
                } else if (itype >= 1u && itype <= 24u) { // I_16x16
                    mb.is_i16x16 = 1;
                    set_mb_intra_modes_dc(mbx, mby);
                    const int m = static_cast<int>(itype - 1u);
                    const int pred_mode = m & 3;
                    const int cbp_c = (m >> 2) % 3;
                    const int cbp_l = (m >= 12) ? 15 : 0;
                    mb.cbp_luma = static_cast<uint8_t>(cbp_l);
                    mb.cbp_chroma = static_cast<uint8_t>(cbp_c);

                    const int chroma_mode = pps_.cabac
                        ? cabac_decode_chroma_pred(cabac, avail_a, ma, avail_b, mb_top)
                        : static_cast<int>(br.read_ue());
                    mb.chroma_pred_mode = static_cast<uint8_t>(std::clamp(chroma_mode, 0, 3));

                    const int dq = pps_.cabac ? cabac_decode_qp_delta(cabac, prev_qp_delta) : br.read_se();
                    prev_qp_delta = dq;
                    qp = ((qp + dq) % 52 + 52) % 52;
                    mb.qp = static_cast<uint8_t>(qp);

                    pred_i16x16(mbx, mby, pred_mode, avail_a, avail_b);
                    pred_chroma8x8(cur_u_, mbx, mby, chroma_mode, avail_a, avail_b);
                    pred_chroma8x8(cur_v_, mbx, mby, chroma_mode, avail_a, avail_b);

                    const uint8_t* w4 = pps_.scaling.s4[0];
                    int16_t dc_raw[16]{}, dc_mat[16]{};
                    if (pps_.cabac) {
                        const int ca = avail_a ? ((ma->is_pcm) ? 1 : (ma->is_i16x16 ? ma->cbf_dc_y : 0)) : 1;
                        const int cb = avail_b ? ((mb_top->is_pcm) ? 1 : (mb_top->is_i16x16 ? mb_top->cbf_dc_y : 0)) : 1;
                        cabac.decode_residual_block(0, 16, ca, cb, dc_raw, mb.cbf_dc_y);
                    } else {
                        int ncdc = h264_detail::decode_cavlc_block(br, get_nc_y(mbx * 4u, mby * 4u), 16, dc_raw);
                        mb.cbf_dc_y = ncdc > 0 ? 1 : 0;
                    }
                    for (int k = 0; k < 16; ++k) dc_mat[h264_detail::kZigzag4x4[k]] = dc_raw[k];
                    h264_detail::hadamard_4x4(dc_mat, qp, w4[0]);

                    for (int b = 0; b < 16; ++b) {
                        const uint32_t bx = mbx * 4u + h264_detail::kBlkX[b];
                        const uint32_t by = mby * 4u + h264_detail::kBlkY[b];
                        const size_t idx = static_cast<size_t>(by) * bw4 + bx;
                        int16_t ac[15]{};
                        int nc = 0;
                        if (cbp_l) {
                            if (pps_.cabac) {
                                int ca = 0, cb = 0;
                                cbf_cond_y(bx, by, true, ca, cb);
                                uint8_t cf = 0;
                                nc = cabac.decode_residual_block(1, 15, ca, cb, ac, cf);
                                cbf_y_[idx] = cf;
                            } else {
                                nc = h264_detail::decode_cavlc_block(br, get_nc_y(bx, by), 15, ac);
                                cbf_y_[idx] = nc > 0 ? 1 : 0;
                            }
                        }
                        nz_y_[idx] = static_cast<uint8_t>(nc);
                        const int16_t dc_val = dc_mat[h264_detail::kBlkY[b] * 4 + h264_detail::kBlkX[b]];
                        if (nc > 0 || dc_val != 0) {
                            int16_t blk[16]{};
                            blk[0] = dc_val;
                            for (int k = 0; k < 15; ++k) blk[h264_detail::kZigzag4x4[k + 1]] = ac[k];
                            h264_detail::dequant_4x4(blk, qp, true, w4);
                            uint8_t* dst = cur_y_.data() + static_cast<ptrdiff_t>(by * 4u) * ys + static_cast<ptrdiff_t>(bx * 4u);
                            dsp_ops().idct4x4_add(dst, static_cast<int>(y_stride_), blk);
                        }
                    }
                    decode_chroma_residual(mbx, mby, cbp_c, qp, true);
                }
            } else {
                // ============================================================
                // Inter Macroblock (P-slice 0..4, B-slice 0..22)
                // ============================================================
                set_mb_intra_modes_dc(mbx, mby);
                const int bx0 = static_cast<int>(mbx * 4u);
                const int by0 = static_cast<int>(mby * 4u);
                fill_motion(bx0, by0, 4, 4, 0, -1, 0, 0, 0, 0);
                fill_motion(bx0, by0, 4, 4, 1, -1, 0, 0, 0, 0);

                bool no_sub_lt_8x8 = true;

                if (slice_type == 0 || slice_type == 3) { // P-slice Inter
                    if (raw_type == 0u) { // P_L0_16x16
                        const int8_t r0 = decode_ref_idx_syntax(bx0, by0, 0, num_ref_l0);
                        int pmx = 0, pmy = 0;
                        predict_mv(bx0, by0, 4, 4, 0, r0, cur_slice_id, pmx, pmy);
                        const int dx = decode_mvd_syntax(bx0, by0, 0, 0);
                        const int dy = decode_mvd_syntax(bx0, by0, 0, 1);
                        fill_motion(bx0, by0, 4, 4, 0, r0, pmx + dx, pmy + dy, dx, dy);
                        mc_block(mbx * 16u, mby * 16u, 16, 16, ref_from_list(list0, r0), pmx + dx, pmy + dy, nullptr, 0, 0);
                    } else if (raw_type == 1u) { // P_L0_L0_16x8
                        const int8_t r0 = decode_ref_idx_syntax(bx0, by0, 0, num_ref_l0);
                        const int8_t r1 = decode_ref_idx_syntax(bx0, by0 + 2, 0, num_ref_l0);
                        int pmx0 = 0, pmy0 = 0;
                        predict_mv(bx0, by0, 4, 2, 0, r0, cur_slice_id, pmx0, pmy0);
                        const int dx0 = decode_mvd_syntax(bx0, by0, 0, 0);
                        const int dy0 = decode_mvd_syntax(bx0, by0, 0, 1);
                        fill_motion(bx0, by0, 4, 2, 0, r0, pmx0 + dx0, pmy0 + dy0, dx0, dy0);

                        int pmx1 = 0, pmy1 = 0;
                        predict_mv(bx0, by0 + 2, 4, 2, 0, r1, cur_slice_id, pmx1, pmy1);
                        const int dx1 = decode_mvd_syntax(bx0, by0 + 2, 0, 0);
                        const int dy1 = decode_mvd_syntax(bx0, by0 + 2, 0, 1);
                        fill_motion(bx0, by0 + 2, 4, 2, 0, r1, pmx1 + dx1, pmy1 + dy1, dx1, dy1);

                        mc_block(mbx * 16u, mby * 16u,      16, 8, ref_from_list(list0, r0), pmx0 + dx0, pmy0 + dy0, nullptr, 0, 0);
                        mc_block(mbx * 16u, mby * 16u + 8u, 16, 8, ref_from_list(list0, r1), pmx1 + dx1, pmy1 + dy1, nullptr, 0, 0);
                    } else if (raw_type == 2u) { // P_L0_L0_8x16
                        const int8_t r0 = decode_ref_idx_syntax(bx0, by0, 0, num_ref_l0);
                        const int8_t r1 = decode_ref_idx_syntax(bx0 + 2, by0, 0, num_ref_l0);
                        int pmx0 = 0, pmy0 = 0;
                        predict_mv(bx0, by0, 2, 4, 0, r0, cur_slice_id, pmx0, pmy0);
                        const int dx0 = decode_mvd_syntax(bx0, by0, 0, 0);
                        const int dy0 = decode_mvd_syntax(bx0, by0, 0, 1);
                        fill_motion(bx0, by0, 2, 4, 0, r0, pmx0 + dx0, pmy0 + dy0, dx0, dy0);

                        int pmx1 = 0, pmy1 = 0;
                        predict_mv(bx0 + 2, by0, 2, 4, 0, r1, cur_slice_id, pmx1, pmy1);
                        const int dx1 = decode_mvd_syntax(bx0 + 2, by0, 0, 0);
                        const int dy1 = decode_mvd_syntax(bx0 + 2, by0, 0, 1);
                        fill_motion(bx0 + 2, by0, 2, 4, 0, r1, pmx1 + dx1, pmy1 + dy1, dx1, dy1);

                        mc_block(mbx * 16u,      mby * 16u, 8, 16, ref_from_list(list0, r0), pmx0 + dx0, pmy0 + dy0, nullptr, 0, 0);
                        mc_block(mbx * 16u + 8u, mby * 16u, 8, 16, ref_from_list(list0, r1), pmx1 + dx1, pmy1 + dy1, nullptr, 0, 0);
                    } else { // P_8x8 (3) or P_8x8ref0 (4)
                        uint32_t sub_type[4]{};
                        for (int q = 0; q < 4; ++q) {
                            sub_type[q] = std::min<uint32_t>(
                                pps_.cabac ? cabac_decode_sub_mb_type(cabac, slice_type) : br.read_ue(), 3u);
                            if (sub_type[q] != 0u) no_sub_lt_8x8 = false;
                        }
                        int8_t sub_ref[4]{0, 0, 0, 0};
                        if (raw_type != 4u) {
                            for (int q = 0; q < 4; ++q) {
                                sub_ref[q] = decode_ref_idx_syntax(bx0 + (q & 1) * 2, by0 + (q >> 1) * 2, 0, num_ref_l0);
                                fill_motion(bx0 + (q & 1) * 2, by0 + (q >> 1) * 2, 2, 2, 0, sub_ref[q], 0, 0, 0, 0);
                            }
                        } else {
                            for (int q = 0; q < 4; ++q) {
                                fill_motion(bx0 + (q & 1) * 2, by0 + (q >> 1) * 2, 2, 2, 0, 0, 0, 0, 0, 0);
                            }
                        }
                        for (int q = 0; q < 4; ++q) {
                            const int qx = bx0 + (q & 1) * 2;
                            const int qy = by0 + (q >> 1) * 2;
                            const auto shape = h264_detail::kPSubMbTypes[sub_type[q]].shape;
                            const int sw = (shape == h264_detail::kPart8x8 || shape == h264_detail::kPart8x4) ? 2 : 1;
                            const int sh = (shape == h264_detail::kPart8x8 || shape == h264_detail::kPart4x8) ? 2 : 1;
                            const int n_sub = (2 / sw) * (2 / sh);
                            for (int s = 0; s < n_sub; ++s) {
                                const int sx = qx + ((sw == 1) ? (s & 1) : 0);
                                const int sy = qy + ((sh == 1) ? ((sw == 2) ? s : (s >> 1)) : 0);
                                int pmx = 0, pmy = 0;
                                predict_mv(sx, sy, sw, sh, 0, sub_ref[q], cur_slice_id, pmx, pmy);
                                const int dx = decode_mvd_syntax(sx, sy, 0, 0);
                                const int dy = decode_mvd_syntax(sx, sy, 0, 1);
                                fill_motion(sx, sy, sw, sh, 0, sub_ref[q], pmx + dx, pmy + dy, dx, dy);
                                mc_block(static_cast<uint32_t>(sx * 4), static_cast<uint32_t>(sy * 4),
                                         static_cast<uint32_t>(sw * 4), static_cast<uint32_t>(sh * 4),
                                         ref_from_list(list0, sub_ref[q]), pmx + dx, pmy + dy, nullptr, 0, 0);
                            }
                        }
                    }
                } else { // B-slice Inter (raw_type 0..22)
                    const uint32_t btype = std::min<uint32_t>(raw_type, 22u);
                    const auto& info = h264_detail::kBMbTypes[btype];

                    if (btype == 0u) { // B_Direct_16x16
                        if (!sps_.direct_8x8_inference) no_sub_lt_8x8 = false;
                        for (int q = 0; q < 4; ++q) {
                            const int qx = bx0 + (q & 1) * 2;
                            const int qy = by0 + (q >> 1) * 2;
                            int8_t r0 = -1, r1 = -1;
                            int mx0 = 0, my0 = 0, mx1 = 0, my1 = 0;
                            derive_b_direct(qx, qy, 2, 2, direct_spatial_mv_pred, cur_slice_id, cur_poc,
                                            list0, list1, r0, mx0, my0, r1, mx1, my1);
                            fill_motion(qx, qy, 2, 2, 0, r0, mx0, my0, 0, 0);
                            fill_motion(qx, qy, 2, 2, 1, r1, mx1, my1, 0, 0);
                            mc_block(static_cast<uint32_t>(qx * 4), static_cast<uint32_t>(qy * 4), 8, 8,
                                     ref_from_list(list0, r0), mx0, my0,
                                     ref_from_list(list1, r1), mx1, my1);
                        }
                    } else if (info.shape != h264_detail::kPart8x8) { // 16x16, 16x8, 8x16
                        const int n_parts = (info.shape == h264_detail::kPart16x16) ? 1 : 2;
                        const int pw = (info.shape == h264_detail::kPart8x16) ? 2 : 4;
                        const int ph = (info.shape == h264_detail::kPart16x8) ? 2 : 4;
                        const h264_detail::PredDir dirs[2] = {info.dir0, info.dir1};
                        const int px[2] = {bx0, bx0 + ((info.shape == h264_detail::kPart8x16) ? 2 : 0)};
                        const int py[2] = {by0, by0 + ((info.shape == h264_detail::kPart16x8) ? 2 : 0)};

                        int8_t r[2][2] = {{-1, -1}, {-1, -1}};
                        // Decode ref_idx L0, then L1
                        for (int l = 0; l < 2; ++l) {
                            const uint32_t max_r = (l == 0) ? num_ref_l0 : num_ref_l1;
                            for (int p = 0; p < n_parts; ++p) {
                                const bool uses = (l == 0)
                                    ? (dirs[p] == h264_detail::kPredL0 || dirs[p] == h264_detail::kPredBi)
                                    : (dirs[p] == h264_detail::kPredL1 || dirs[p] == h264_detail::kPredBi);
                                if (uses) {
                                    r[l][p] = decode_ref_idx_syntax(px[p], py[p], l, max_r);
                                    fill_motion(px[p], py[p], pw, ph, l, r[l][p], 0, 0, 0, 0);
                                }
                            }
                        }
                        // Decode MVD L0, then L1
                        int mx[2][2]{}, my[2][2]{};
                        for (int l = 0; l < 2; ++l) {
                            for (int p = 0; p < n_parts; ++p) {
                                if (r[l][p] < 0) continue;
                                int pmx = 0, pmy = 0;
                                predict_mv(px[p], py[p], pw, ph, l, r[l][p], cur_slice_id, pmx, pmy);
                                const int dx = decode_mvd_syntax(px[p], py[p], l, 0);
                                const int dy = decode_mvd_syntax(px[p], py[p], l, 1);
                                mx[l][p] = pmx + dx;
                                my[l][p] = pmy + dy;
                                fill_motion(px[p], py[p], pw, ph, l, r[l][p], mx[l][p], my[l][p], dx, dy);
                            }
                        }
                        for (int p = 0; p < n_parts; ++p) {
                            mc_block(static_cast<uint32_t>(px[p] * 4), static_cast<uint32_t>(py[p] * 4),
                                     static_cast<uint32_t>(pw * 4), static_cast<uint32_t>(ph * 4),
                                     ref_from_list(list0, r[0][p]), mx[0][p], my[0][p],
                                     ref_from_list(list1, r[1][p]), mx[1][p], my[1][p]);
                        }
                    } else { // B_8x8 (type 22)
                        uint32_t sub_type[4]{};
                        for (int q = 0; q < 4; ++q) {
                            sub_type[q] = std::min<uint32_t>(
                                pps_.cabac ? cabac_decode_sub_mb_type(cabac, slice_type) : br.read_ue(), 12u);
                            const auto& si = h264_detail::kBSubMbTypes[sub_type[q]];
                            if (si.shape != h264_detail::kPart8x8) no_sub_lt_8x8 = false;
                            if (si.dir == h264_detail::kPredDirect && !sps_.direct_8x8_inference) no_sub_lt_8x8 = false;
                        }
                        int8_t sr[2][4] = {{-1,-1,-1,-1}, {-1,-1,-1,-1}};
                        // Decode ref_idx L0 then L1
                        for (int l = 0; l < 2; ++l) {
                            const uint32_t max_r = (l == 0) ? num_ref_l0 : num_ref_l1;
                            for (int q = 0; q < 4; ++q) {
                                const auto dir = h264_detail::kBSubMbTypes[sub_type[q]].dir;
                                const bool uses = (l == 0)
                                    ? (dir == h264_detail::kPredL0 || dir == h264_detail::kPredBi)
                                    : (dir == h264_detail::kPredL1 || dir == h264_detail::kPredBi);
                                if (uses) {
                                    sr[l][q] = decode_ref_idx_syntax(bx0 + (q & 1) * 2, by0 + (q >> 1) * 2, l, max_r);
                                    fill_motion(bx0 + (q & 1) * 2, by0 + (q >> 1) * 2, 2, 2, l, sr[l][q], 0, 0, 0, 0);
                                }
                            }
                        }
                        // Decode MVD L0 then L1
                        for (int l = 0; l < 2; ++l) {
                            for (int q = 0; q < 4; ++q) {
                                if (sr[l][q] < 0) continue;
                                const int qx = bx0 + (q & 1) * 2;
                                const int qy = by0 + (q >> 1) * 2;
                                const auto shape = h264_detail::kBSubMbTypes[sub_type[q]].shape;
                                const int sw = (shape == h264_detail::kPart8x8 || shape == h264_detail::kPart8x4) ? 2 : 1;
                                const int sh = (shape == h264_detail::kPart8x8 || shape == h264_detail::kPart4x8) ? 2 : 1;
                                const int n_sub = (2 / sw) * (2 / sh);
                                for (int s = 0; s < n_sub; ++s) {
                                    const int sx = qx + ((sw == 1) ? (s & 1) : 0);
                                    const int sy = qy + ((sh == 1) ? ((sw == 2) ? s : (s >> 1)) : 0);
                                    int pmx = 0, pmy = 0;
                                    predict_mv(sx, sy, sw, sh, l, sr[l][q], cur_slice_id, pmx, pmy);
                                    const int dx = decode_mvd_syntax(sx, sy, l, 0);
                                    const int dy = decode_mvd_syntax(sx, sy, l, 1);
                                    fill_motion(sx, sy, sw, sh, l, sr[l][q], pmx + dx, pmy + dy, dx, dy);
                                }
                            }
                        }
                        // Perform motion compensation for all 4 quadrants
                        for (int q = 0; q < 4; ++q) {
                            const int qx = bx0 + (q & 1) * 2;
                            const int qy = by0 + (q >> 1) * 2;
                            const auto& si = h264_detail::kBSubMbTypes[sub_type[q]];
                            if (si.dir == h264_detail::kPredDirect) {
                                int8_t r0 = -1, r1 = -1;
                                int mx0 = 0, my0 = 0, mx1 = 0, my1 = 0;
                                derive_b_direct(qx, qy, 2, 2, direct_spatial_mv_pred, cur_slice_id, cur_poc,
                                                list0, list1, r0, mx0, my0, r1, mx1, my1);
                                fill_motion(qx, qy, 2, 2, 0, r0, mx0, my0, 0, 0);
                                fill_motion(qx, qy, 2, 2, 1, r1, mx1, my1, 0, 0);
                                mc_block(static_cast<uint32_t>(qx * 4), static_cast<uint32_t>(qy * 4), 8, 8,
                                         ref_from_list(list0, r0), mx0, my0,
                                         ref_from_list(list1, r1), mx1, my1);
                            } else {
                                const int sw = (si.shape == h264_detail::kPart8x8 || si.shape == h264_detail::kPart8x4) ? 2 : 1;
                                const int sh = (si.shape == h264_detail::kPart8x8 || si.shape == h264_detail::kPart4x8) ? 2 : 1;
                                const int n_sub = (2 / sw) * (2 / sh);
                                for (int s = 0; s < n_sub; ++s) {
                                    const int sx = qx + ((sw == 1) ? (s & 1) : 0);
                                    const int sy = qy + ((sh == 1) ? ((sw == 2) ? s : (s >> 1)) : 0);
                                    const size_t gi = static_cast<size_t>(sy) * bw4 + static_cast<size_t>(sx);
                                    mc_block(static_cast<uint32_t>(sx * 4), static_cast<uint32_t>(sy * 4),
                                             static_cast<uint32_t>(sw * 4), static_cast<uint32_t>(sh * 4),
                                             ref_from_list(list0, ref_idx_[0][gi]), mv_x_[0][gi], mv_y_[0][gi],
                                             ref_from_list(list1, ref_idx_[1][gi]), mv_x_[1][gi], mv_y_[1][gi]);
                                }
                            }
                        }
                    }
                }

                // Inter CBP, transform_size_8x8_flag, mb_qp_delta, and residual (§7.3.5)
                uint8_t cbp = 0;
                if (pps_.cabac) {
                    cbp = cabac_decode_cbp(cabac, mbx, mby, cur_slice_id);
                } else {
                    uint32_t cbp_idx = br.read_ue();
                    cbp = (cbp_idx < 48u) ? h264_detail::kCbpInter[cbp_idx] : 0u;
                }
                const int cbp_l = cbp & 15;
                const int cbp_c = cbp >> 4;
                mb.cbp_luma = static_cast<uint8_t>(cbp_l);
                mb.cbp_chroma = static_cast<uint8_t>(cbp_c);

                bool use_8x8 = false;
                if (pps_.transform_8x8_mode && cbp_l > 0 && no_sub_lt_8x8) {
                    if (pps_.cabac) {
                        const size_t inc = (avail_a && ma->transform_8x8 ? 1u : 0u) +
                                           (avail_b && mb_top->transform_8x8 ? 1u : 0u);
                        use_8x8 = cabac.decode_decision(399u + inc) != 0;
                    } else {
                        use_8x8 = br.read(1) != 0;
                    }
                }
                mb.transform_8x8 = use_8x8 ? 1 : 0;

                if (cbp_l > 0 || cbp_c > 0) {
                    const int dq = pps_.cabac ? cabac_decode_qp_delta(cabac, prev_qp_delta) : br.read_se();
                    prev_qp_delta = dq;
                    qp = ((qp + dq) % 52 + 52) % 52;
                } else {
                    prev_qp_delta = 0;
                }
                mb.qp = static_cast<uint8_t>(qp);

                if (use_8x8) {
                    decode_luma_8x8_residual(mbx, mby, cbp_l, qp, false);
                } else {
                    decode_luma_4x4_residual(mbx, mby, cbp_l, qp, false);
                }
                decode_chroma_residual(mbx, mby, cbp_c, qp, false);
            }

            ++mb_idx;
            if (pps_.cabac) {
                if (cabac.decode_terminate()) break;
            }
        }

        // In-loop deblocking filter (§8.7) BEFORE storing into DPB
        deblock_frame(disable_deblock_idc, alpha_off, beta_off, cur_slice_id);

        if (is_ref) {
            store_dpb_frame(frame_num, cur_poc, is_idr, mmco);
        }
        return true;
    }

    StreamInfo stream_;
    Sps sps_;
    Pps pps_;
    std::array<Sps, 32> sps_table_{};
    std::array<Pps, 256> pps_table_{};
    uint32_t avcc_nal_len_size_ = 4;
    uint32_t width_ = 0, height_ = 0;
    uint32_t y_stride_ = 0, c_stride_ = 0;
    std::vector<uint8_t> cur_y_, cur_u_, cur_v_;

    // Multi-frame sliding-window DPB (up to 16 reference frames)
    std::vector<DpbFrame> dpb_;
    int32_t prev_poc_msb_ = 0;
    int32_t prev_poc_lsb_ = 0;
    uint32_t slice_counter_ = 0;

    // Per-MB and per-4x4-block decoding state
    std::vector<MbInfo> mbs_;
    std::vector<uint8_t> nz_y_, nz_u_, nz_v_;
    std::vector<uint8_t> cbf_y_, cbf_u_, cbf_v_;
    std::vector<int8_t> intra_mode_;
    std::vector<int16_t> mv_x_[2], mv_y_[2];
    std::vector<int16_t> mvd_x_[2], mvd_y_[2];
    std::vector<int8_t> ref_idx_[2];
};

} // namespace media
