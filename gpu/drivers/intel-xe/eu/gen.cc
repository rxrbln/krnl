// Intel EU hardware generation table: Gfx4 to Gfx12.5 and Xe2
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "gen.h"
#include "cg.h"

namespace fb::xe::eu {

namespace {

struct FieldRow {
    F f;
    FieldBits b;
};

constexpr FieldRow one(F f, uint8_t hi, uint8_t lo, uint8_t shift = 0) { return {f, {1, shift, {{hi, lo}}}}; }
constexpr FieldRow two(F f, BitRange a, BitRange b, uint8_t shift = 0) { return {f, {2, shift, {a, b}}}; }
constexpr FieldRow none(F f) { return {f, {}}; }

template <size_t N> constexpr Layout derive(const Layout& base, const FieldRow (&rows)[N]) {
    Layout l = base;
    for (const FieldRow& r : rows) l.f[static_cast<size_t>(r.f)] = r.b;
    return l;
}

// --- Gfx4 to Gfx7.5 ------------------------------------------------------------------------------------------------

constexpr FieldRow kGfx4Rows[] = {
    one(F::kOpcode, 6, 0), one(F::kAlign16, 8, 8), one(F::kNoMask, 9, 9), one(F::kDdClear, 10, 10),
    one(F::kDdCheck, 11, 11), one(F::kGroup, 13, 12, 3), one(F::kThreadCtrl, 15, 14), one(F::kPred, 19, 16),
    one(F::kPredInv, 20, 20), one(F::kExec, 23, 21), one(F::kCmod, 27, 24), one(F::kDebug, 30, 30),
    one(F::kSat, 31, 31), one(F::kFlagSub, 89, 89),
    one(F::kDst + kOfFile, 33, 32), one(F::kDst + kOfType, 36, 34), one(F::kDst + kOfNr, 60, 53),
    one(F::kDst + kOfSub, 52, 48), one(F::kDst + kOfSub16, 52, 52, 4), one(F::kDst + kOfAddrMode, 63, 63),
    one(F::kDst + kOfAddrSub, 60, 58), one(F::kDst + kOfAddrImm, 57, 48), one(F::kDst + kOfAddrImm16, 57, 52, 4),
    one(F::kDst + kOfHstride, 62, 61), one(F::kDstMask, 51, 48),
    one(F::kSrc0 + kOfFile, 38, 37), one(F::kSrc0 + kOfType, 41, 39), one(F::kSrc0 + kOfNr, 76, 69),
    one(F::kSrc0 + kOfSub, 68, 64), one(F::kSrc0 + kOfSub16, 68, 68, 4), one(F::kSrc0 + kOfAddrMode, 79, 79),
    one(F::kSrc0 + kOfAddrSub, 76, 74), one(F::kSrc0 + kOfAddrImm, 73, 64), one(F::kSrc0 + kOfAddrImm16, 73, 68, 4),
    one(F::kSrc0 + kOfAbs, 77, 77), one(F::kSrc0 + kOfNeg, 78, 78), one(F::kSrc0 + kOfHstride, 81, 80),
    one(F::kSrc0 + kOfWidth, 84, 82), one(F::kSrc0 + kOfVstride, 88, 85),
    two(F::kSrc0 + kOfSwizzle, {83, 80}, {67, 64}),
    one(F::kSrc1 + kOfFile, 43, 42), one(F::kSrc1 + kOfType, 46, 44), one(F::kSrc1 + kOfNr, 108, 101),
    one(F::kSrc1 + kOfSub, 100, 96), one(F::kSrc1 + kOfSub16, 100, 100, 4), one(F::kSrc1 + kOfAddrMode, 111, 111),
    one(F::kSrc1 + kOfAddrSub, 108, 106), one(F::kSrc1 + kOfAddrImm, 105, 96),
    one(F::kSrc1 + kOfAddrImm16, 105, 100, 4), one(F::kSrc1 + kOfAbs, 109, 109), one(F::kSrc1 + kOfNeg, 110, 110),
    one(F::kSrc1 + kOfHstride, 113, 112), one(F::kSrc1 + kOfWidth, 116, 114), one(F::kSrc1 + kOfVstride, 120, 117),
    two(F::kSrc1 + kOfSwizzle, {115, 112}, {99, 96}),
    one(F::kImm, 127, 96), one(F::kJump, 111, 96), one(F::kPop, 115, 112),
    one(F::kSfid, 123, 120), one(F::kEot, 127, 127), one(F::kDesc, 119, 96), one(F::kBaseMrf, 27, 24),
};
constexpr FieldRow kGfx45Rows[] = {one(F::kMaskEx, 28, 28)};
constexpr FieldRow kGfx5Rows[] = {one(F::kSfid, 95, 92), one(F::kDesc, 124, 96)};
constexpr FieldRow kGfx6Rows[] = {
    none(F::kMaskEx), none(F::kBaseMrf), none(F::kPop),
    one(F::kAccWr, 28, 28), one(F::kMathFn, 27, 24), one(F::kSfid, 27, 24),
    one(F::kJump, 63, 48), one(F::kJip, 111, 96), one(F::kUip, 127, 112),
    one(F::kTFlagSub, 33, 33), one(F::kTDstMrf, 32, 32), one(F::kTDstNr, 63, 56), one(F::kTDstSub16, 55, 53, 2), one(F::kTDstMask, 52, 49),
    one(F::kT0 + kTfAbs, 36, 36), one(F::kT0 + kTfNeg, 37, 37), one(F::kT1 + kTfAbs, 38, 38),
    one(F::kT1 + kTfNeg, 39, 39), one(F::kT2 + kTfAbs, 40, 40), one(F::kT2 + kTfNeg, 41, 41),
    one(F::kT0 + kTfRep, 64, 64), one(F::kT0 + kTfSwizzle, 72, 65), one(F::kT0 + kTfSub16, 75, 73, 2),
    one(F::kT0 + kTfNr, 83, 76),
    one(F::kT1 + kTfRep, 85, 85), one(F::kT1 + kTfSwizzle, 93, 86), one(F::kT1 + kTfSub16, 96, 94, 2),
    one(F::kT1 + kTfNr, 104, 97),
    one(F::kT2 + kTfRep, 106, 106), one(F::kT2 + kTfSwizzle, 114, 107), one(F::kT2 + kTfSub16, 117, 115, 2),
    one(F::kT2 + kTfNr, 125, 118),
};
constexpr FieldRow kGfx7Rows[] = {
    none(F::kJump), none(F::kTDstMrf), one(F::kFlagNr, 90, 90), one(F::kTFlagNr, 34, 34), one(F::kTDstType, 45, 44),
    one(F::kTSrcType, 43, 42), two(F::kGroup, {13, 12}, {47, 47}, 2),
};
constexpr FieldRow kGfx75Rows[] = {one(F::kImm64Lo, 95, 64), one(F::kImm64Hi, 127, 96)}; // DIM

// --- Gfx8 to Gfx11 -------------------------------------------------------------------------------------------------

constexpr FieldRow kGfx8Rows[] = {
    two(F::kGroup, {13, 12}, {11, 11}, 2), one(F::kDdClear, 9, 9), one(F::kDdCheck, 10, 10),
    one(F::kBranchCtrl, 28, 28), one(F::kFlagSub, 32, 32), one(F::kFlagNr, 33, 33), one(F::kNoMask, 34, 34),
    one(F::kDst + kOfFile, 36, 35), one(F::kDst + kOfType, 40, 37),
    one(F::kSrc0 + kOfFile, 42, 41), one(F::kSrc0 + kOfType, 46, 43),
    one(F::kSrc1 + kOfFile, 90, 89), one(F::kSrc1 + kOfType, 94, 91),
    one(F::kDst + kOfAddrSub, 60, 57), two(F::kDst + kOfAddrImm, {47, 47}, {56, 48}),
    two(F::kDst + kOfAddrImm16, {47, 47}, {56, 52}, 4),
    one(F::kSrc0 + kOfAddrSub, 76, 73), two(F::kSrc0 + kOfAddrImm, {95, 95}, {72, 64}),
    two(F::kSrc0 + kOfAddrImm16, {95, 95}, {72, 68}, 4),
    one(F::kSrc1 + kOfAddrSub, 108, 105), two(F::kSrc1 + kOfAddrImm, {121, 121}, {104, 96}),
    two(F::kSrc1 + kOfAddrImm16, {121, 121}, {104, 100}, 4),
    one(F::kImm64Lo, 95, 64), one(F::kImm64Hi, 127, 96), one(F::kJip, 127, 96), one(F::kUip, 95, 64),
    one(F::kTFlagSub, 32, 32), one(F::kTFlagNr, 33, 33), one(F::kTDstType, 48, 46), one(F::kTSrcType, 45, 43),
    one(F::kT2 + kTfHalf, 35, 35), one(F::kT1 + kTfHalf, 36, 36),
    one(F::kT0 + kTfAbs, 37, 37), one(F::kT0 + kTfNeg, 38, 38), one(F::kT1 + kTfAbs, 39, 39),
    one(F::kT1 + kTfNeg, 40, 40), one(F::kT2 + kTfAbs, 41, 41), one(F::kT2 + kTfNeg, 42, 42),
};
constexpr FieldRow kGfx9Rows[] = {
    one(F::kDesc, 126, 96), one(F::kDescReg, 77, 77), one(F::kExDescReg, 61, 61), one(F::kExDescSub, 82, 80, 2),
    two(F::kT0 + kTfSub16, {75, 73}, {84, 84}, 1), two(F::kT1 + kTfSub16, {96, 94}, {105, 105}, 1),
    two(F::kT2 + kTfSub16, {117, 115}, {126, 126}, 1),
    one(F::kSsFlagSub, 32, 32), one(F::kSsFlagNr, 33, 33), one(F::kSsNoMask, 34, 34), one(F::kSsDstFile, 35, 35),
    one(F::kSsSrc1File, 36, 36), one(F::kSsDstType, 40, 37), one(F::kSsSrc1Nr, 51, 44), one(F::kSsDstSub, 52, 52, 4),
    one(F::kSsDstNr, 60, 53), one(F::kSsSrc0Sub, 68, 68, 4), one(F::kSsSrc0Nr, 76, 69),
    two(F::kSsExDesc, {95, 80}, {67, 64}),
};
constexpr FieldRow kGfx11Rows[] = {
    none(F::kAlign16), none(F::kImm64Lo), none(F::kImm64Hi), none(F::kTSrcType), none(F::kT1 + kTfHalf),
    none(F::kT2 + kTfHalf), none(F::kT0 + kTfSub16), none(F::kT1 + kTfSub16), none(F::kT2 + kTfSub16),
    none(F::kTDstSub16), none(F::kTDstMask), none(F::kT0 + kTfRep), none(F::kT1 + kTfRep), none(F::kT2 + kTfRep),
    none(F::kT0 + kTfSwizzle), none(F::kT1 + kTfSwizzle), none(F::kT2 + kTfSwizzle),
    one(F::kTExec, 35, 35), one(F::kTDstArf, 36, 36), one(F::kTDstSub, 55, 54, 3), one(F::kTDstHstride, 49, 49),
    one(F::kT0 + kTfIsImm, 43, 43), one(F::kT1 + kTfArf, 44, 44), one(F::kT2 + kTfIsImm, 45, 45),
    one(F::kT0 + kTfType, 66, 64), one(F::kT0 + kTfVstride, 68, 67), one(F::kT0 + kTfHstride, 70, 69),
    one(F::kT0 + kTfSub, 75, 71), one(F::kT0 + kTfImm, 82, 67),
    one(F::kT1 + kTfType, 87, 85), one(F::kT1 + kTfVstride, 89, 88), one(F::kT1 + kTfHstride, 91, 90),
    one(F::kT1 + kTfSub, 96, 92),
    one(F::kT2 + kTfType, 108, 106), one(F::kT2 + kTfHstride, 112, 111), one(F::kT2 + kTfSub, 117, 113),
    one(F::kT2 + kTfImm, 124, 109),
};

// --- Gfx12 (Xe-LP, Xe-HPG) and Xe2 ---------------------------------------------------------------------------------

constexpr FieldRow kXeRows[] = {
    one(F::kOpcode, 6, 0), one(F::kSwsb, 15, 8), one(F::kExec, 18, 16), one(F::kGroup, 21, 19, 2),
    one(F::kFlagSub, 22, 22), one(F::kFlagNr, 23, 23), one(F::kPred, 27, 24), one(F::kPredInv, 28, 28),
    one(F::kDebug, 30, 30), one(F::kNoMask, 31, 31), one(F::kAtomic, 32, 32), one(F::kAccWr, 33, 33),
    one(F::kBranchCtrl, 33, 33), one(F::kFusion, 33, 33), one(F::kSat, 34, 34), one(F::kCmod, 95, 92),
    one(F::kMathFn, 95, 92), one(F::kSyncFn, 95, 92),
    one(F::kImm, 127, 96), one(F::kImm64Lo, 127, 96), one(F::kImm64Hi, 95, 64), one(F::kJip, 127, 96),
    one(F::kUip, 95, 64),
    one(F::kDst + kOfAddrMode, 35, 35), one(F::kDst + kOfType, 39, 36), one(F::kDst + kOfHstride, 49, 48),
    one(F::kDst + kOfFile, 50, 50), one(F::kDst + kOfSub, 55, 51), one(F::kDst + kOfNr, 63, 56),
    one(F::kDst + kOfAddrImm, 59, 50), one(F::kDst + kOfAddrSub, 63, 60),
    one(F::kSrc0 + kOfType, 43, 40), one(F::kSrc0 + kOfAbs, 44, 44), one(F::kSrc0 + kOfNeg, 45, 45),
    one(F::kSrc0 + kOfIsImm, 46, 46), one(F::kSrc0 + kOfHstride, 65, 64), one(F::kSrc0 + kOfFile, 66, 66),
    one(F::kSrc0 + kOfSub, 71, 67), one(F::kSrc0 + kOfNr, 79, 72), one(F::kSrc0 + kOfAddrImm, 75, 66),
    one(F::kSrc0 + kOfAddrSub, 79, 76), one(F::kSrc0 + kOfAddrMode, 80, 80), one(F::kSrc0 + kOfWidth, 83, 81),
    one(F::kSrc0 + kOfVstride, 87, 84),
    one(F::kSrc1 + kOfIsImm, 47, 47), one(F::kSrc1 + kOfType, 91, 88), one(F::kSrc1 + kOfHstride, 97, 96),
    one(F::kSrc1 + kOfFile, 98, 98), one(F::kSrc1 + kOfSub, 103, 99), one(F::kSrc1 + kOfNr, 111, 104),
    one(F::kSrc1 + kOfAddrImm, 107, 98), one(F::kSrc1 + kOfAddrSub, 111, 108), one(F::kSrc1 + kOfAddrMode, 112, 112),
    one(F::kSrc1 + kOfWidth, 115, 113), one(F::kSrc1 + kOfVstride, 119, 116), one(F::kSrc1 + kOfAbs, 120, 120),
    one(F::kSrc1 + kOfNeg, 121, 121),
    one(F::kTExec, 39, 39), one(F::kTDstType, 38, 36), one(F::kTDstHstride, 48, 48), one(F::kTDstFile, 50, 50),
    one(F::kTDstSub, 55, 51), one(F::kTDstNr, 63, 56), one(F::kTFlagSub, 22, 22), one(F::kTFlagNr, 23, 23),
    one(F::kT0 + kTfType, 42, 40), two(F::kT0 + kTfVstride, {43, 43}, {35, 35}), one(F::kT0 + kTfAbs, 44, 44),
    one(F::kT0 + kTfNeg, 45, 45), one(F::kT0 + kTfIsImm, 46, 46), one(F::kT0 + kTfHstride, 65, 64),
    one(F::kT0 + kTfFile, 66, 66), one(F::kT0 + kTfSub, 71, 67), one(F::kT0 + kTfNr, 79, 72),
    one(F::kT0 + kTfImm, 79, 64),
    one(F::kT1 + kTfType, 90, 88), two(F::kT1 + kTfVstride, {91, 91}, {83, 83}), one(F::kT1 + kTfAbs, 86, 86),
    one(F::kT1 + kTfNeg, 87, 87), one(F::kT1 + kTfHstride, 97, 96), one(F::kT1 + kTfFile, 98, 98),
    one(F::kT1 + kTfSub, 103, 99), one(F::kT1 + kTfNr, 111, 104),
    one(F::kT2 + kTfType, 82, 80), one(F::kT2 + kTfAbs, 84, 84), one(F::kT2 + kTfNeg, 85, 85),
    one(F::kT2 + kTfIsImm, 47, 47), one(F::kT2 + kTfHstride, 113, 112), one(F::kT2 + kTfFile, 114, 114),
    one(F::kT2 + kTfSub, 119, 115), one(F::kT2 + kTfNr, 127, 120), one(F::kT2 + kTfImm, 127, 112),
    one(F::kBfnCmod, 45, 44), two(F::kBfnFn, {95, 92}, {87, 84}),
    one(F::kDpasRcount, 45, 43), one(F::kDpasSdepth, 49, 48), one(F::kDpasSub1, 87, 86), one(F::kDpasSub2, 85, 84),
    one(F::kSfid, 95, 92), one(F::kEot, 34, 34), one(F::kExBso, 39, 39), one(F::kDescReg, 48, 48),
    one(F::kExDescReg, 49, 49), one(F::kExDescSub, 42, 40, 2), one(F::kSrc1Len, 103, 99),
    {F::kDesc, {5, 0, {{123, 122}, {71, 67}, {55, 51}, {121, 113}, {91, 81}}}},
    {F::kExDesc, {5, 6, {{127, 124}, {97, 96}, {65, 64}, {47, 35}, {103, 99}}}},
};
constexpr FieldRow kXe2Rows[] = {
    one(F::kSwsb, 17, 8), one(F::kExec, 20, 18), one(F::kFlagSub, 21, 21), one(F::kFlagNr, 23, 22),
    one(F::kGroup, 25, 24, 3), one(F::kPred, 27, 26), none(F::kAccWr), none(F::kFusion),
    one(F::kTFlagSub, 21, 21), one(F::kTFlagNr, 23, 22),
    one(F::kSrc0 + kOfVstride, 86, 84), one(F::kSrc1 + kOfVstride, 118, 116),
    two(F::kDst + kOfSub, {55, 51}, {33, 33}), two(F::kDst + kOfAddrImm, {59, 50}, {33, 33}),
    two(F::kSrc0 + kOfSub, {71, 67}, {87, 87}), two(F::kSrc0 + kOfAddrImm, {75, 66}, {87, 87}),
    one(F::kSrc1 + kOfSub, 103, 99, 1), one(F::kSrc1 + kOfAddrImm, 107, 98, 1),
    one(F::kTDstSub, 55, 51, 1), one(F::kT0 + kTfSub, 71, 67, 1), one(F::kT1 + kTfSub, 103, 99, 1),
    one(F::kT2 + kTfSub, 119, 115, 1),
    {F::kExDescExtra, {5, 0, {{127, 124}, {97, 96}, {65, 64}, {47, 43}, {39, 36}}}},
};

constexpr Layout kGfx4Layout = derive(Layout{}, kGfx4Rows);
constexpr Layout kGfx45Layout = derive(kGfx4Layout, kGfx45Rows);
constexpr Layout kGfx5Layout = derive(kGfx45Layout, kGfx5Rows);
constexpr Layout kGfx6Layout = derive(kGfx5Layout, kGfx6Rows);
constexpr Layout kGfx7Layout = derive(kGfx6Layout, kGfx7Rows);
constexpr Layout kGfx75Layout = derive(kGfx7Layout, kGfx75Rows);
constexpr Layout kGfx8Layout = derive(kGfx75Layout, kGfx8Rows);
constexpr Layout kGfx9Layout = derive(kGfx8Layout, kGfx9Rows);
constexpr Layout kGfx11Layout = derive(kGfx9Layout, kGfx11Rows);
constexpr Layout kXeLayout = derive(Layout{}, kXeRows);
constexpr Layout kXe2Layout = derive(kXeLayout, kXe2Rows);

// --- Opcodes -------------------------------------------------------------------------------------------------------

struct OpRow {
    Op op;
    const char* name;
    Fmt fmt;
    uint8_t hw;
    uint16_t from, to; // verx10 range
};

constexpr uint16_t kAny = 0, kEnd = 0xffff;
constexpr OpRow kOpRows[] = {
    {Op::kIllegal, "illegal", Fmt::kPlain, 0, kAny, kEnd},
    {Op::kSync, "sync", Fmt::kOne, 1, 120, kEnd},
    {Op::kMov, "mov", Fmt::kOne, 1, kAny, 119}, {Op::kMov, "mov", Fmt::kOne, 97, 120, kEnd},
    {Op::kSel, "sel", Fmt::kTwo, 2, kAny, 119}, {Op::kSel, "sel", Fmt::kTwo, 98, 120, kEnd},
    {Op::kMovi, "movi", Fmt::kTwo, 3, 45, 119}, {Op::kMovi, "movi", Fmt::kTwo, 99, 120, kEnd},
    {Op::kNot, "not", Fmt::kOne, 4, kAny, 119}, {Op::kNot, "not", Fmt::kOne, 100, 120, kEnd},
    {Op::kAnd, "and", Fmt::kTwo, 5, kAny, 119}, {Op::kAnd, "and", Fmt::kTwo, 101, 120, kEnd},
    {Op::kOr, "or", Fmt::kTwo, 6, kAny, 119}, {Op::kOr, "or", Fmt::kTwo, 102, 120, kEnd},
    {Op::kXor, "xor", Fmt::kTwo, 7, kAny, 119}, {Op::kXor, "xor", Fmt::kTwo, 103, 120, kEnd},
    {Op::kShr, "shr", Fmt::kTwo, 8, kAny, 119}, {Op::kShr, "shr", Fmt::kTwo, 104, 120, kEnd},
    {Op::kShl, "shl", Fmt::kTwo, 9, kAny, 119}, {Op::kShl, "shl", Fmt::kTwo, 105, 120, kEnd},
    {Op::kDim, "dim", Fmt::kOne, 10, 75, 75},
    {Op::kSmov, "smov", Fmt::kTwo, 10, 80, 119}, {Op::kSmov, "smov", Fmt::kTwo, 106, 120, kEnd},
    {Op::kAsr, "asr", Fmt::kTwo, 12, kAny, 119}, {Op::kAsr, "asr", Fmt::kTwo, 108, 120, kEnd},
    {Op::kRor, "ror", Fmt::kTwo, 14, 110, 119}, {Op::kRor, "ror", Fmt::kTwo, 110, 120, kEnd},
    {Op::kRol, "rol", Fmt::kTwo, 15, 110, 119}, {Op::kRol, "rol", Fmt::kTwo, 111, 120, kEnd},
    {Op::kCmp, "cmp", Fmt::kTwo, 16, kAny, 119}, {Op::kCmp, "cmp", Fmt::kTwo, 112, 120, kEnd},
    {Op::kCmpn, "cmpn", Fmt::kTwo, 17, kAny, 119}, {Op::kCmpn, "cmpn", Fmt::kTwo, 113, 120, kEnd},
    {Op::kCsel, "csel", Fmt::kThree, 18, 80, 119}, {Op::kCsel, "csel", Fmt::kThree, 114, 120, kEnd},
    {Op::kF32to16, "f32to16", Fmt::kOne, 19, 70, 75}, {Op::kF16to32, "f16to32", Fmt::kOne, 20, 70, 75},
    {Op::kBfrev, "bfrev", Fmt::kOne, 23, 70, 119}, {Op::kBfrev, "bfrev", Fmt::kOne, 119, 120, kEnd},
    {Op::kBfe, "bfe", Fmt::kThree, 24, 70, 119}, {Op::kBfe, "bfe", Fmt::kThree, 120, 120, kEnd},
    {Op::kBfi1, "bfi1", Fmt::kTwo, 25, 70, 119}, {Op::kBfi1, "bfi1", Fmt::kTwo, 121, 120, kEnd},
    {Op::kBfi2, "bfi2", Fmt::kThree, 26, 70, 119}, {Op::kBfi2, "bfi2", Fmt::kThree, 122, 120, kEnd},
    {Op::kBfn, "bfn", Fmt::kThree, 107, 125, kEnd},
    {Op::kJmpi, "jmpi", Fmt::kBranch1, 32, kAny, kEnd}, {Op::kBrd, "brd", Fmt::kBranch1, 33, 70, kEnd},
    {Op::kIf, "if", Fmt::kBranch2, 34, kAny, kEnd}, {Op::kIff, "iff", Fmt::kBranch2, 35, kAny, 50},
    {Op::kBrc, "brc", Fmt::kBranch2, 35, 70, kEnd}, {Op::kElse, "else", Fmt::kBranch2, 36, kAny, kEnd},
    {Op::kEndif, "endif", Fmt::kBranch1, 37, kAny, kEnd}, {Op::kDo, "do", Fmt::kBranch1, 38, kAny, 50},
    {Op::kWhile, "while", Fmt::kBranch1, 39, kAny, kEnd}, {Op::kBreak, "break", Fmt::kBranch2, 40, kAny, kEnd},
    {Op::kCont, "cont", Fmt::kBranch2, 41, kAny, kEnd}, {Op::kHalt, "halt", Fmt::kBranch2, 42, kAny, kEnd},
    {Op::kCalla, "calla", Fmt::kBranch1, 43, 75, kEnd}, {Op::kCall, "call", Fmt::kBranch1, 44, 60, kEnd},
    {Op::kRet, "ret", Fmt::kBranch1, 45, 60, kEnd}, {Op::kGoto, "goto", Fmt::kBranch2, 46, 80, kEnd},
    {Op::kJoin, "join", Fmt::kBranch1, 47, 80, kEnd},
    {Op::kWait, "wait", Fmt::kOne, 48, kAny, 119},
    {Op::kSend, "send", Fmt::kSend, 49, kAny, 119}, {Op::kSend, "send", Fmt::kSplitSend, 49, 120, kEnd},
    {Op::kSendc, "sendc", Fmt::kSend, 50, kAny, 119}, {Op::kSendc, "sendc", Fmt::kSplitSend, 50, 120, kEnd},
    {Op::kSends, "sends", Fmt::kSplitSend, 51, 90, 119}, {Op::kSendsc, "sendsc", Fmt::kSplitSend, 52, 90, 119},
    {Op::kMath, "math", Fmt::kTwo, 56, 60, kEnd},
    {Op::kAdd, "add", Fmt::kTwo, 64, kAny, kEnd}, {Op::kMul, "mul", Fmt::kTwo, 65, kAny, kEnd},
    {Op::kAvg, "avg", Fmt::kTwo, 66, kAny, kEnd}, {Op::kFrc, "frc", Fmt::kOne, 67, kAny, kEnd},
    {Op::kRndu, "rndu", Fmt::kOne, 68, kAny, kEnd}, {Op::kRndd, "rndd", Fmt::kOne, 69, kAny, kEnd},
    {Op::kRnde, "rnde", Fmt::kOne, 70, kAny, kEnd}, {Op::kRndz, "rndz", Fmt::kOne, 71, kAny, kEnd},
    {Op::kMac, "mac", Fmt::kTwo, 72, kAny, kEnd}, {Op::kMach, "mach", Fmt::kTwo, 73, kAny, kEnd},
    {Op::kLzd, "lzd", Fmt::kOne, 74, kAny, kEnd}, {Op::kFbh, "fbh", Fmt::kOne, 75, 70, kEnd},
    {Op::kFbl, "fbl", Fmt::kOne, 76, 70, kEnd}, {Op::kCbit, "cbit", Fmt::kOne, 77, 70, kEnd},
    {Op::kAddc, "addc", Fmt::kTwo, 78, 70, kEnd}, {Op::kSubb, "subb", Fmt::kTwo, 79, 70, kEnd},
    {Op::kSad2, "sad2", Fmt::kTwo, 80, kAny, 110}, {Op::kSada2, "sada2", Fmt::kTwo, 81, kAny, 110},
    {Op::kAdd3, "add3", Fmt::kThree, 82, 125, kEnd},
    {Op::kMacl, "macl", Fmt::kTwo, 83, 200, kEnd}, {Op::kSrnd, "srnd", Fmt::kTwo, 84, 200, kEnd},
    {Op::kDp4, "dp4", Fmt::kTwo, 84, kAny, 109}, {Op::kDph, "dph", Fmt::kTwo, 85, kAny, 109},
    {Op::kDp3, "dp3", Fmt::kTwo, 86, kAny, 109}, {Op::kDp2, "dp2", Fmt::kTwo, 87, kAny, 109},
    {Op::kDp4a, "dp4a", Fmt::kThree, 88, 120, kEnd}, {Op::kDpas, "dpas", Fmt::kDpas, 89, 125, kEnd},
    {Op::kLine, "line", Fmt::kTwo, 89, kAny, 109}, {Op::kPln, "pln", Fmt::kTwo, 90, 45, 109},
    {Op::kMad, "mad", Fmt::kThree, 91, 60, kEnd}, {Op::kLrp, "lrp", Fmt::kThree, 92, 60, 109},
    {Op::kMadm, "madm", Fmt::kThree, 93, 80, kEnd},
    {Op::kNenop, "nenop", Fmt::kPlain, 125, 45, 45},
    {Op::kNop, "nop", Fmt::kPlain, 126, kAny, 119}, {Op::kNop, "nop", Fmt::kPlain, 96, 120, kEnd},
};

constexpr OpTable opcodes(uint16_t verx10) {
    OpTable t{};
    for (uint8_t& h : t.hw) h = 0xff;
    for (const OpRow& r : kOpRows) {
        if (verx10 < r.from || verx10 > r.to) continue;
        t.hw[static_cast<uint8_t>(r.op)] = r.hw;
        t.fmt[static_cast<uint8_t>(r.op)] = r.fmt;
        t.op_of[r.hw] = static_cast<uint8_t>(r.op);
    }
    return t;
}

constexpr OpTable kOps40 = opcodes(40), kOps45 = opcodes(45), kOps50 = opcodes(50), kOps60 = opcodes(60),
                  kOps70 = opcodes(70), kOps75 = opcodes(75), kOps80 = opcodes(80), kOps90 = opcodes(90),
                  kOps110 = opcodes(110), kOps120 = opcodes(120), kOps125 = opcodes(125), kOps200 = opcodes(200);

// --- Operand types -------------------------------------------------------------------------------------------------

struct TypeRow {
    Type t;
    int8_t reg, imm, three;
};

template <size_t N> constexpr TypeCodes type_codes(const TypeRow (&rows)[N]) {
    TypeCodes c{};
    for (uint32_t k = 0; k < kTypes; ++k) c.reg[k] = c.imm[k] = c.three[k] = -1;
    for (uint32_t k = 0; k < 8; ++k) c.three_int[k] = c.three_float[k] = -1;
    for (const TypeRow& r : rows) {
        const uint32_t k = static_cast<uint32_t>(r.t);
        c.reg[k] = r.reg, c.imm[k] = r.imm, c.three[k] = r.three;
        if (r.three >= 0) (type_is_float(r.t) ? c.three_float : c.three_int)[r.three] = static_cast<int8_t>(k);
    }
    return c;
}

constexpr TypeRow kGfx4Types[] = { // align16 3 source codes from Gfx7 on
    {Type::kUD, 0, 0, 2}, {Type::kD, 1, 1, 1}, {Type::kUW, 2, 2, -1}, {Type::kW, 3, 3, -1}, {Type::kUB, 4, -1, -1},
    {Type::kB, 5, -1, -1}, {Type::kDF, 6, 10, 3}, {Type::kF, 7, 7, 0}, {Type::kUQ, 8, 8, -1}, {Type::kQ, 9, 9, -1},
    {Type::kHF, 10, 11, 4}, {Type::kUV, -1, 4, -1}, {Type::kVF, -1, 5, -1}, {Type::kV, -1, 6, -1},
};
constexpr TypeRow kGfx11Types[] = { // align1 3 source codes
    {Type::kUD, 0, 0, 0}, {Type::kD, 1, 1, 1}, {Type::kUW, 2, 2, 2}, {Type::kW, 3, 3, 3}, {Type::kUB, 4, -1, 4},
    {Type::kB, 5, -1, 5}, {Type::kHF, 8, 8, 0}, {Type::kF, 9, 9, 1}, {Type::kUV, -1, 4, -1}, {Type::kV, -1, 5, -1},
    {Type::kVF, -1, 11, -1},
};
constexpr TypeRow kXeTypes[] = {
    {Type::kUB, 0, -1, 0}, {Type::kUW, 1, 1, 1}, {Type::kUD, 2, 2, 2}, {Type::kUQ, 3, 3, 3}, {Type::kB, 4, -1, 4},
    {Type::kW, 5, 5, 5}, {Type::kD, 6, 6, 6}, {Type::kQ, 7, 7, 7}, {Type::kHF, 9, 9, 1}, {Type::kF, 10, 10, 2},
    {Type::kDF, 11, 11, 3}, {Type::kBF, 13, 13, 5}, {Type::kUV, -1, 0, -1}, {Type::kV, -1, 4, -1},
    {Type::kVF, -1, 8, -1},
};
constexpr TypeCodes kGfx4Codes = type_codes(kGfx4Types), kGfx11Codes = type_codes(kGfx11Types),
                    kXeCodes = type_codes(kXeTypes);

constexpr uint32_t bit(Type t) { return 1u << static_cast<uint32_t>(t); }
constexpr uint32_t kBaseTypes = bit(Type::kUB) | bit(Type::kB) | bit(Type::kUW) | bit(Type::kW) | bit(Type::kUD) |
                                bit(Type::kD) | bit(Type::kF) | bit(Type::kV) | bit(Type::kVF);
// No UV on Gfx6, though elk_reg_type.c lists it: on an HD 3000 lanes numbered with it collide, 4 to 7 with 0 to 3
constexpr uint32_t kGfx6Types = kBaseTypes, kGfx7Types = kBaseTypes | bit(Type::kUV) | bit(Type::kDF),
                   kInt64 = bit(Type::kQ) | bit(Type::kUQ), kGfx12Types = kBaseTypes | bit(Type::kUV) | bit(Type::kHF);

// --- Generations ---------------------------------------------------------------------------------------------------

constexpr Gen gen(const char* name, uint16_t verx10, const Layout* l, const OpTable* o, const TypeCodes* t,
                  uint32_t mask) {
    Gen g{};
    g.name = name, g.verx10 = verx10, g.layout = l, g.ops = o, g.types = t, g.type_mask = mask;
    const bool xe2 = verx10 >= 200, xe = verx10 >= 120;
    g.grf_bytes = xe2 ? 64 : 32, g.grf_shift = xe2 ? 6 : 5;
    g.grfs = 128, g.large_grfs = verx10 >= 125 && !xe2 ? 256 : 0;
    g.mrfs = verx10 >= 70 ? 0 : verx10 >= 60 ? 24 : 16;
    g.group_unit = xe2 || verx10 < 70 ? 8 : 4;
    g.jump_unit = verx10 >= 80 ? 1 : verx10 >= 50 ? 8 : 16;
    g.jmpi_unit = verx10 >= 75 ? 1 : g.jump_unit;
    g.vxh_code = xe2 ? 7 : 15;
    g.swsb = xe2 ? SwsbModel::kXe2 : verx10 >= 125 ? SwsbModel::kGfx125 : xe ? SwsbModel::kGfx12 : SwsbModel::kNone;
    g.sbids = xe ? 16 : 0;
    g.flow = xe ? FlowModel::kXe : verx10 >= 80 ? FlowModel::kGfx8 : verx10 >= 70 ? FlowModel::kGfx7
             : verx10 >= 60 ? FlowModel::kGfx6 : FlowModel::kGfx4;
    g.align16 = verx10 < 110, g.align1_3src = verx10 >= 110;
    g.has_lsc = g.has_systolic = verx10 >= 125;
    g.has_dword_mul = verx10 >= 80 && verx10 < 110;
    g.vec4_dispatch = verx10 < 80, g.split_send = verx10 >= 90;
    g.scratch_surface = verx10 >= 70 && verx10 < 80;
    g.scratch_bti = g.scratch_surface ? kBtScratch : verx10 >= 80 ? 253 : 255;
    g.scratch_lsc = verx10 >= 125 && !xe2;
    return g;
}

constexpr Gen lpg(Gen g, bool systolic) {
    g.df_math = true, g.has_systolic = systolic;
    return g;
}

constexpr Gen kGens[] = {
    gen("gfx4", 40, &kGfx4Layout, &kOps40, &kGfx4Codes, kBaseTypes),
    gen("gfx4.5", 45, &kGfx45Layout, &kOps45, &kGfx4Codes, kBaseTypes),
    gen("gfx5", 50, &kGfx5Layout, &kOps50, &kGfx4Codes, kBaseTypes),
    gen("gfx6", 60, &kGfx6Layout, &kOps60, &kGfx4Codes, kGfx6Types),
    gen("gfx7", 70, &kGfx7Layout, &kOps70, &kGfx4Codes, kGfx7Types),
    gen("gfx7.5", 75, &kGfx75Layout, &kOps75, &kGfx4Codes, kGfx7Types),
    gen("gfx8", 80, &kGfx8Layout, &kOps80, &kGfx4Codes, kGfx7Types | kInt64 | bit(Type::kHF)),
    gen("gfx9", 90, &kGfx9Layout, &kOps90, &kGfx4Codes, kGfx7Types | kInt64 | bit(Type::kHF)),
    gen("gfx11", 110, &kGfx11Layout, &kOps110, &kGfx11Codes, kGfx12Types),
    gen("gfx12", 120, &kXeLayout, &kOps120, &kXeCodes, kGfx12Types),
    gen("gfx12.5", 125, &kXeLayout, &kOps125, &kXeCodes, kGfx12Types | bit(Type::kBF)),
    // Xe-LPG (Meteor Lake, Arrow Lake U/S) and Xe-LPG+ (Arrow Lake H): Gfx12.5 with doubles in the math pipe; no BF16
    // or DPAS on Xe-LPG (Mesa MTL_CONFIG, arl_h; no PRM). gen_for(125) finds gfx12.5, gen_for_ip() these.
    lpg(gen("xe-lpg", 125, &kXeLayout, &kOps125, &kXeCodes, kGfx12Types | bit(Type::kDF)), false),
    lpg(gen("xe-lpg+", 125, &kXeLayout, &kOps125, &kXeCodes, kGfx12Types | bit(Type::kDF) | bit(Type::kBF)), true),
    gen("xe2", 200, &kXe2Layout, &kOps200, &kXeCodes, kGfx12Types | bit(Type::kBF) | bit(Type::kDF) | kInt64),
};

} // namespace

const Gen& gfx12() { return kGens[9]; }
static_assert(kGens[9].verx10 == 120);

const Gen* gen_for(uint32_t verx10) {
    for (const Gen& g : kGens)
        if (g.verx10 == verx10) return &g;
    return nullptr;
}
const Gen* gen_for_ip(uint32_t ip) {
    if (ip >= 1270 && ip <= 1274) return &kGens[ip == 1274 ? 12 : 11];
    return gen_for(ip >= 2000 ? 200 : ip >= 1250 ? 125 : ip >= 1200 ? 120 : ip / 10);
}
static_assert(kGens[11].df_math && !kGens[11].has_systolic && kGens[12].df_math && kGens[12].has_systolic);

const Gen* gen_at(uint32_t index) { return index < sizeof(kGens) / sizeof(kGens[0]) ? &kGens[index] : nullptr; }

const char* op_name(Op op) {
    if (op == Op::kLabel) return "label";
    for (const OpRow& r : kOpRows)
        if (r.op == op) return r.name;
    return "?";
}

} // namespace fb::xe::eu
