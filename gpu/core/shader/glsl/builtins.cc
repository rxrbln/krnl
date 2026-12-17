// GLSL built-in function signatures, overload resolution and built-in variable declarations
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {
namespace {

// Parameter / return patterns. N binds a generic vector size, (C, R) a matrix shape.
enum P : uint8_t {
    pVoid, pF, pB, pV2, pV3, pV4,
    pG,              // float genType, N = 1..4
    pGO,             // out float genType, N = 1..4
    pGB,             // bool genType, N = 1..4
    pGI, pI,         // int genType, N = 1..4 / int
    pGIO, pGUO,      // out int / uint genType, N = 1..4
    pGU, pU,         // uint genType, N = 1..4 / uint
    pVN, pIN, pUN, pBN, // vecN / ivecN / uvecN / bvecN, N = 2..4
    pM, pMT,         // matCxR / matRxC
    pMR, pMC,        // vecR / vecC (outerProduct)
    pMS,             // square matCxC
    pA,              // atomic_uint
};

constexpr uint8_t fFrag = 1, fVert = 2, fDesk = 4, f120 = 8, fDeriv = 16, fArr = 32, f130 = 64,
                  fLod = 128; // GL_ARB_shader_texture_lod
constexpr uint32_t fGeom = 256, fBits = 512, // GL_ARB_shader_bit_encoding
                   fGather = 1024, fLodq = 2048, fLevels = 4096, // GL_ARB_texture_gather, _query_lod, _query_levels
                   f140 = 8192, f150 = 16384, fPack = 32768; // GL_ARB_shading_language_packing
constexpr uint32_t fMem = 1u << 16,     // GL_ARB_shader_storage_buffer_object or GL_ARB_compute_shader
                   fBar = 1u << 17,     // or GL_ARB_shader_image_load_store
                   fSync = 1u << 21,    // compute and control shaders
                   fGs5 = 1u << 22,     // GL_ARB_gpu_shader5
                   fComp = 1u << 18, fCtr = 1u << 19, fCtrOps = 1u << 20; // compute shaders, GL_ARB_shader_atomic_counters and _ops
constexpr uint32_t fG4 = 1u << 23,     // GLSL 1.30 or GL_EXT_gpu_shader4
                   fG4Only = 1u << 24, // names of GL_EXT_gpu_shader4
                   fDerCtl = 1u << 25, fTexSmp = 1u << 26, fVote = 1u << 27, // GL_ARB_derivative_control, _shader_texture_image_samples, _shader_group_vote
                   f460 = 1u << 28,    // names without the suffix of their extension
                   f310 = 1u << 29,    // also in GLSL ES 3.10
                   fSel = 1u << 30;    // GLSL ES 3.10, GLSL 4.50 or GL_ARB_ES3_1_compatibility

struct Fn {
    const char* name;
    In in;
    P ret;
    uint8_t np;
    P p[4];
    uint32_t flags;
};

constexpr Fn kFns[] = {
#define ATOMIC(name, in) {name, In::in, pI, 2, {pI, pI}, fMem}, {name, In::in, pU, 2, {pU, pU}, fMem}
    ATOMIC("atomicAdd", kAtomicAdd), ATOMIC("atomicMin", kAtomicMin), ATOMIC("atomicMax", kAtomicMax), ATOMIC("atomicAnd", kAtomicAnd),
    ATOMIC("atomicOr", kAtomicOr), ATOMIC("atomicXor", kAtomicXor), ATOMIC("atomicExchange", kAtomicExchange),
#undef ATOMIC
    {"atomicCompSwap", In::kAtomicCompSwap, pI, 3, {pI, pI, pI}, fMem},
    {"atomicCompSwap", In::kAtomicCompSwap, pU, 3, {pU, pU, pU}, fMem},
    {"memoryBarrier", In::kMemoryBarrier, pVoid, 0, {}, fMem | fBar},
    {"memoryBarrierBuffer", In::kMemoryBarrier, pVoid, 0, {}, fMem},
    {"memoryBarrierAtomicCounter", In::kMemoryBarrier, pVoid, 0, {}, fMem},
    {"memoryBarrierImage", In::kMemoryBarrier, pVoid, 0, {}, fMem},
    {"memoryBarrierShared", In::kMemoryBarrier, pVoid, 0, {}, fComp},
    {"groupMemoryBarrier", In::kMemoryBarrier, pVoid, 0, {}, fComp},
    {"barrier", In::kBarrier, pVoid, 0, {}, fSync},
    {"atomicCounter", In::kCounterRead, pU, 1, {pA}, fCtr},
    {"atomicCounterIncrement", In::kCounterInc, pU, 1, {pA}, fCtr},
    {"atomicCounterDecrement", In::kCounterDec, pU, 1, {pA}, fCtr},
    {"atomicCounterAddARB", In::kCounterAdd, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterSubtractARB", In::kCounterSub, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterMinARB", In::kCounterMin, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterMaxARB", In::kCounterMax, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterAndARB", In::kCounterAnd, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterOrARB", In::kCounterOr, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterXorARB", In::kCounterXor, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterExchangeARB", In::kCounterExchange, pU, 2, {pA, pU}, fCtrOps},
    {"atomicCounterCompSwapARB", In::kCounterCompSwap, pU, 3, {pA, pU, pU}, fCtrOps},
    {"atomicCounterAdd", In::kCounterAdd, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterSubtract", In::kCounterSub, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterMin", In::kCounterMin, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterMax", In::kCounterMax, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterAnd", In::kCounterAnd, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterOr", In::kCounterOr, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterXor", In::kCounterXor, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterExchange", In::kCounterExchange, pU, 2, {pA, pU}, fCtr | f460},
    {"atomicCounterCompSwap", In::kCounterCompSwap, pU, 3, {pA, pU, pU}, fCtr | f460},
    {"EmitVertex", In::kEmitVertex, pVoid, 0, {}, fGeom},
    {"EndPrimitive", In::kEndPrimitive, pVoid, 0, {}, fGeom},
    {"EmitStreamVertex", In::kEmitStreamVertex, pVoid, 1, {pI}, fGeom | fGs5},
    {"EndStreamPrimitive", In::kEndStreamPrimitive, pVoid, 1, {pI}, fGeom | fGs5},
    {"fma", In::kFma, pG, 3, {pG, pG, pG}, fGs5},
    {"frexp", In::kFrexp, pG, 2, {pG, pGIO}, fGs5 | f310},
    {"ldexp", In::kLdexp, pG, 2, {pG, pGI}, fGs5 | f310},
    {"bitfieldExtract", In::kBitfieldExtract, pGI, 3, {pGI, pI, pI}, fGs5 | f310},
    {"bitfieldExtract", In::kBitfieldExtract, pGU, 3, {pGU, pI, pI}, fGs5 | f310},
    {"bitfieldInsert", In::kBitfieldInsert, pGI, 4, {pGI, pGI, pI, pI}, fGs5 | f310},
    {"bitfieldInsert", In::kBitfieldInsert, pGU, 4, {pGU, pGU, pI, pI}, fGs5 | f310},
    {"bitfieldReverse", In::kBitfieldReverse, pGI, 1, {pGI}, fGs5 | f310},
    {"bitfieldReverse", In::kBitfieldReverse, pGU, 1, {pGU}, fGs5 | f310},
    {"bitCount", In::kBitCount, pGI, 1, {pGI}, fGs5 | f310},
    {"bitCount", In::kBitCount, pGI, 1, {pGU}, fGs5 | f310},
    {"findLSB", In::kFindLsb, pGI, 1, {pGI}, fGs5 | f310},
    {"findLSB", In::kFindLsb, pGI, 1, {pGU}, fGs5 | f310},
    {"findMSB", In::kFindMsb, pGI, 1, {pGI}, fGs5 | f310},
    {"findMSB", In::kFindMsb, pGI, 1, {pGU}, fGs5 | f310},
    {"uaddCarry", In::kUaddCarry, pGU, 3, {pGU, pGU, pGUO}, fGs5 | f310},
    {"usubBorrow", In::kUsubBorrow, pGU, 3, {pGU, pGU, pGUO}, fGs5 | f310},
    {"umulExtended", In::kUmulExtended, pVoid, 4, {pGU, pGU, pGUO, pGUO}, fGs5 | f310},
    {"imulExtended", In::kImulExtended, pVoid, 4, {pGI, pGI, pGIO, pGIO}, fGs5 | f310},
    {"interpolateAtCentroid", In::kInterpCentroid, pG, 1, {pG}, fFrag | fGs5},
    {"interpolateAtSample", In::kInterpSample, pG, 2, {pG, pI}, fFrag | fGs5},
    {"interpolateAtOffset", In::kInterpOffset, pG, 2, {pG, pV2}, fFrag | fGs5},
    {"radians", In::kRadians, pG, 1, {pG}, 0},
    {"degrees", In::kDegrees, pG, 1, {pG}, 0},
    {"sin", In::kSin, pG, 1, {pG}, 0},
    {"cos", In::kCos, pG, 1, {pG}, 0},
    {"tan", In::kTan, pG, 1, {pG}, 0},
    {"asin", In::kAsin, pG, 1, {pG}, 0},
    {"acos", In::kAcos, pG, 1, {pG}, 0},
    {"atan", In::kAtan2, pG, 2, {pG, pG}, 0},
    {"atan", In::kAtan, pG, 1, {pG}, 0},
    {"pow", In::kPow, pG, 2, {pG, pG}, 0},
    {"exp", In::kExp, pG, 1, {pG}, 0},
    {"log", In::kLog, pG, 1, {pG}, 0},
    {"exp2", In::kExp2, pG, 1, {pG}, 0},
    {"log2", In::kLog2, pG, 1, {pG}, 0},
    {"sqrt", In::kSqrt, pG, 1, {pG}, 0},
    {"inversesqrt", In::kInvSqrt, pG, 1, {pG}, 0},
    {"abs", In::kAbs, pG, 1, {pG}, 0},
    {"sign", In::kSign, pG, 1, {pG}, 0},
    {"floor", In::kFloor, pG, 1, {pG}, 0},
    {"ceil", In::kCeil, pG, 1, {pG}, 0},
    {"fract", In::kFract, pG, 1, {pG}, 0},
    {"mod", In::kMod, pG, 2, {pG, pG}, 0},
    {"mod", In::kMod, pG, 2, {pG, pF}, 0},
    // Integer abs/sign/min/max/clamp are GLSL 1.30 but offered in every version, as other implementations do.
    {"abs", In::kAbs, pGI, 1, {pGI}, 0},
    {"sign", In::kSign, pGI, 1, {pGI}, 0},
    {"min", In::kMin, pGI, 2, {pGI, pGI}, 0},
    {"min", In::kMin, pGI, 2, {pGI, pI}, 0},
    {"max", In::kMax, pGI, 2, {pGI, pGI}, 0},
    {"max", In::kMax, pGI, 2, {pGI, pI}, 0},
    {"clamp", In::kClamp, pGI, 3, {pGI, pGI, pGI}, 0},
    {"clamp", In::kClamp, pGI, 3, {pGI, pI, pI}, 0},
    {"min", In::kMin, pGU, 2, {pGU, pGU}, f130 | fG4},
    {"min", In::kMin, pGU, 2, {pGU, pU}, f130 | fG4},
    {"max", In::kMax, pGU, 2, {pGU, pGU}, f130 | fG4},
    {"max", In::kMax, pGU, 2, {pGU, pU}, f130 | fG4},
    {"clamp", In::kClamp, pGU, 3, {pGU, pGU, pGU}, f130 | fG4},
    {"clamp", In::kClamp, pGU, 3, {pGU, pU, pU}, f130 | fG4},
    {"min", In::kMin, pG, 2, {pG, pG}, 0},
    {"min", In::kMin, pG, 2, {pG, pF}, 0},
    {"max", In::kMax, pG, 2, {pG, pG}, 0},
    {"max", In::kMax, pG, 2, {pG, pF}, 0},
    {"clamp", In::kClamp, pG, 3, {pG, pG, pG}, 0},
    {"clamp", In::kClamp, pG, 3, {pG, pF, pF}, 0},
    {"mix", In::kMix, pG, 3, {pG, pG, pG}, 0},
    {"mix", In::kMix, pG, 3, {pG, pG, pF}, 0},
    {"mix", In::kMixSel, pG, 3, {pG, pG, pGB}, f130},
    {"mix", In::kMixSel, pGI, 3, {pGI, pGI, pGB}, fSel},
    {"mix", In::kMixSel, pGU, 3, {pGU, pGU, pGB}, fSel},
    {"mix", In::kMixSel, pGB, 3, {pGB, pGB, pGB}, fSel},
    {"sinh", In::kSinh, pG, 1, {pG}, f130},
    {"cosh", In::kCosh, pG, 1, {pG}, f130},
    {"tanh", In::kTanh, pG, 1, {pG}, f130},
    {"asinh", In::kAsinh, pG, 1, {pG}, f130},
    {"acosh", In::kAcosh, pG, 1, {pG}, f130},
    {"atanh", In::kAtanh, pG, 1, {pG}, f130},
    {"trunc", In::kTrunc, pG, 1, {pG}, f130},
    {"round", In::kRound, pG, 1, {pG}, f130 | fG4},
    {"truncate", In::kTrunc, pG, 1, {pG}, fG4Only},
    {"roundEven", In::kRound, pG, 1, {pG}, f130},
    {"isnan", In::kIsnan, pGB, 1, {pG}, f130},
    {"isinf", In::kIsinf, pGB, 1, {pG}, f130},
    {"floatBitsToInt", In::kBitcast, pGI, 1, {pG}, fDesk | fBits},
    {"floatBitsToUint", In::kBitcast, pGU, 1, {pG}, fDesk | fBits},
    {"intBitsToFloat", In::kBitcast, pG, 1, {pGI}, fDesk | fBits},
    {"uintBitsToFloat", In::kBitcast, pG, 1, {pGU}, fDesk | fBits},
    {"modf", In::kModf, pG, 2, {pG, pGO}, f130},
    {"step", In::kStep, pG, 2, {pG, pG}, 0},
    {"step", In::kStep, pG, 2, {pF, pG}, 0},
    {"smoothstep", In::kSmoothstep, pG, 3, {pG, pG, pG}, 0},
    {"smoothstep", In::kSmoothstep, pG, 3, {pF, pF, pG}, 0},
    {"length", In::kLength, pF, 1, {pG}, 0},
    {"distance", In::kDistance, pF, 2, {pG, pG}, 0},
    {"dot", In::kDot, pF, 2, {pG, pG}, 0},
    {"cross", In::kCross, pV3, 2, {pV3, pV3}, 0},
    {"normalize", In::kNormalize, pG, 1, {pG}, 0},
    {"ftransform", In::kFtransform, pV4, 0, {}, fVert | fDesk},
    {"faceforward", In::kFaceforward, pG, 3, {pG, pG, pG}, 0},
    {"reflect", In::kReflect, pG, 2, {pG, pG}, 0},
    {"refract", In::kRefract, pG, 3, {pG, pG, pF}, 0},
    {"matrixCompMult", In::kMatrixCompMult, pM, 2, {pM, pM}, 0},
    {"outerProduct", In::kOuterProduct, pM, 2, {pMR, pMC}, fDesk | f120},
    {"transpose", In::kTranspose, pMT, 1, {pM}, fDesk | f120},
    {"determinant", In::kDeterminant, pF, 1, {pMS}, fDesk | f150},
    {"inverse", In::kInverse, pMS, 1, {pMS}, fDesk | f140},
    {"packUnorm2x16", In::kPackUnorm2x16, pU, 1, {pV2}, fDesk | fPack | fGs5},
    {"packSnorm2x16", In::kPackSnorm2x16, pU, 1, {pV2}, fDesk | fPack},
    {"packUnorm4x8", In::kPackUnorm4x8, pU, 1, {pV4}, fDesk | fPack | fGs5 | f310},
    {"packSnorm4x8", In::kPackSnorm4x8, pU, 1, {pV4}, fDesk | fPack | fGs5 | f310},
    {"unpackUnorm2x16", In::kUnpackUnorm2x16, pV2, 1, {pU}, fDesk | fPack | fGs5},
    {"unpackSnorm2x16", In::kUnpackSnorm2x16, pV2, 1, {pU}, fDesk | fPack},
    {"unpackUnorm4x8", In::kUnpackUnorm4x8, pV4, 1, {pU}, fDesk | fPack | fGs5 | f310},
    {"unpackSnorm4x8", In::kUnpackSnorm4x8, pV4, 1, {pU}, fDesk | fPack | fGs5 | f310},
    {"packHalf2x16", In::kPackHalf2x16, pU, 1, {pV2}, fDesk | fPack},
    {"unpackHalf2x16", In::kUnpackHalf2x16, pV2, 1, {pU}, fDesk | fPack},
    {"lessThan", In::kLessThan, pBN, 2, {pVN, pVN}, 0},
    {"lessThan", In::kLessThan, pBN, 2, {pIN, pIN}, 0},
    {"lessThanEqual", In::kLessThanEqual, pBN, 2, {pVN, pVN}, 0},
    {"lessThanEqual", In::kLessThanEqual, pBN, 2, {pIN, pIN}, 0},
    {"greaterThan", In::kGreaterThan, pBN, 2, {pVN, pVN}, 0},
    {"greaterThan", In::kGreaterThan, pBN, 2, {pIN, pIN}, 0},
    {"greaterThanEqual", In::kGreaterThanEqual, pBN, 2, {pVN, pVN}, 0},
    {"greaterThanEqual", In::kGreaterThanEqual, pBN, 2, {pIN, pIN}, 0},
    {"equal", In::kEqual, pBN, 2, {pVN, pVN}, 0},
    {"equal", In::kEqual, pBN, 2, {pIN, pIN}, 0},
    {"equal", In::kEqual, pBN, 2, {pBN, pBN}, 0},
    {"notEqual", In::kNotEqual, pBN, 2, {pVN, pVN}, 0},
    {"notEqual", In::kNotEqual, pBN, 2, {pIN, pIN}, 0},
    {"notEqual", In::kNotEqual, pBN, 2, {pBN, pBN}, 0},
    {"any", In::kAny, pB, 1, {pBN}, 0},
    {"all", In::kAll, pB, 1, {pBN}, 0},
    {"not", In::kNot, pBN, 1, {pBN}, 0},
    {"lessThan", In::kLessThan, pBN, 2, {pUN, pUN}, f130 | fG4},
    {"lessThanEqual", In::kLessThanEqual, pBN, 2, {pUN, pUN}, f130 | fG4},
    {"greaterThan", In::kGreaterThan, pBN, 2, {pUN, pUN}, f130 | fG4},
    {"greaterThanEqual", In::kGreaterThanEqual, pBN, 2, {pUN, pUN}, f130 | fG4},
    {"equal", In::kEqual, pBN, 2, {pUN, pUN}, f130 | fG4},
    {"notEqual", In::kNotEqual, pBN, 2, {pUN, pUN}, f130 | fG4},
    {"dFdx", In::kDFdx, pG, 1, {pG}, fFrag | fDeriv},
    {"dFdy", In::kDFdy, pG, 1, {pG}, fFrag | fDeriv},
    {"fwidth", In::kFwidth, pG, 1, {pG}, fFrag | fDeriv},
    {"dFdxFine", In::kDFdx, pG, 1, {pG}, fFrag | fDerCtl},
    {"dFdxCoarse", In::kDFdx, pG, 1, {pG}, fFrag | fDerCtl},
    {"dFdyFine", In::kDFdy, pG, 1, {pG}, fFrag | fDerCtl},
    {"dFdyCoarse", In::kDFdy, pG, 1, {pG}, fFrag | fDerCtl},
    {"fwidthFine", In::kFwidth, pG, 1, {pG}, fFrag | fDerCtl},
    {"fwidthCoarse", In::kFwidth, pG, 1, {pG}, fFrag | fDerCtl},
    {"anyInvocationARB", In::kVoteAny, pB, 1, {pB}, fDesk | fVote},
    {"anyInvocation", In::kVoteAny, pB, 1, {pB}, fDesk | f460},
    {"allInvocationsARB", In::kVoteAll, pB, 1, {pB}, fDesk | fVote},
    {"allInvocations", In::kVoteAll, pB, 1, {pB}, fDesk | f460},
    {"allInvocationsEqualARB", In::kVoteEqual, pB, 1, {pB}, fDesk | fVote},
    {"allInvocationsEqual", In::kVoteEqual, pB, 1, {pB}, fDesk | f460},
    {"noise1", In::kNoise1, pF, 1, {pG}, fDesk},
    {"noise2", In::kNoise2, pV2, 1, {pG}, fDesk},
    {"noise3", In::kNoise3, pV3, 1, {pG}, fDesk},
    {"noise4", In::kNoise4, pV4, 1, {pG}, fDesk},
};

// Texture functions: one entry per name and coordinate form; the parameters follow from the sampler type
constexpr uint8_t tProj = kTexProj, tOff = kTexOffset;
struct TexFn {
    const char* name;
    uint8_t form; // TexMode | tProj | tOff
    uint32_t flags;
    uint32_t samps; // bit per Samp
    bool old;       // names before GLSL 1.30: shadow lookups return vec4, float samplers only
};
constexpr uint32_t sb(Samp s) { return 1u << static_cast<uint8_t>(s); }
constexpr uint32_t s1 = sb(Samp::k1D), s2 = sb(Samp::k2D), s3 = sb(Samp::k3D), sC = sb(Samp::kCube), s1S = sb(Samp::k1DShadow),
                   s2S = sb(Samp::k2DShadow), sR = sb(Samp::k2DRect), sRS = sb(Samp::k2DRectShadow), sCS = sb(Samp::kCubeShadow),
                   s1A = sb(Samp::k1DArray), s2A = sb(Samp::k2DArray), sRect = sR | sRS, s1AS = sb(Samp::k1DArrayShadow),
                   s2AS = sb(Samp::k2DArrayShadow), sMs = sb(Samp::k2DMS) | sb(Samp::k2DMSArray),
                   sBuf = sb(Samp::kBuffer), sCA = sb(Samp::kCubeArray), sCAS = sb(Samp::kCubeArrayShadow);
constexpr uint32_t sPlain = s1 | s2 | s3, sArr = s1A | s2A, sProj = sPlain | s1S | s2S,
                   sProjR = sProj | sRect, sGather5 = sRect | s2S | s2AS; // gathers of GL_ARB_gpu_shader5
constexpr TexFn kTexFns[] = {
    {"texture1D", kTexImplicit, fDesk, s1, true},
    {"texture1DProj", kTexImplicit | tProj, fDesk, s1, true},
    {"texture1DLod", kTexLod, fDesk | fVert, s1, true},
    {"texture1DProjLod", kTexLod | tProj, fDesk | fVert, s1, true},
    {"texture2D", kTexImplicit, 0, s2, true},
    {"texture2DProj", kTexImplicit | tProj, 0, s2, true},
    {"texture2DLod", kTexLod, fVert, s2, true},
    {"texture2DProjLod", kTexLod | tProj, fVert, s2, true},
    {"texture3D", kTexImplicit, fDesk, s3, true},
    {"texture3DProj", kTexImplicit | tProj, fDesk, s3, true},
    {"texture3DLod", kTexLod, fDesk | fVert, s3, true},
    {"texture3DProjLod", kTexLod | tProj, fDesk | fVert, s3, true},
    {"textureCube", kTexImplicit, 0, sC, true},
    {"textureCubeLod", kTexLod, fVert, sC, true},
    {"shadow1D", kTexImplicit, fDesk, s1S, true},
    {"shadow1DProj", kTexImplicit | tProj, fDesk, s1S, true},
    {"shadow1DLod", kTexLod, fDesk | fVert, s1S, true},
    {"shadow1DProjLod", kTexLod | tProj, fDesk | fVert, s1S, true},
    {"shadow2D", kTexImplicit, fDesk, s2S, true},
    {"shadow2DProj", kTexImplicit | tProj, fDesk, s2S, true},
    {"shadow2DLod", kTexLod, fDesk | fVert, s2S, true},
    {"shadow2DProjLod", kTexLod | tProj, fDesk | fVert, s2S, true},
    {"texture2DRect", kTexImplicit, fDesk, sR, true},
    {"texture2DRectProj", kTexImplicit | tProj, fDesk, sR, true},
    {"shadow2DRect", kTexImplicit, fDesk, sRS, true},
    {"shadow2DRectProj", kTexImplicit | tProj, fDesk, sRS, true},
    {"texture1DArray", kTexImplicit, fDesk | fArr, s1A, true},
    {"texture1DArrayLod", kTexLod, fDesk | fArr | fVert, s1A, true},
    {"texture2DArray", kTexImplicit, fDesk | fArr, s2A, true},
    {"texture2DArrayLod", kTexLod, fDesk | fArr | fVert, s2A, true},
    {"shadow1DArray", kTexImplicit, fDesk | fArr, s1AS, true},
    {"shadow1DArrayLod", kTexLod, fDesk | fArr | fVert, s1AS, true},
    {"shadow2DArray", kTexImplicit, fDesk | fArr, s2AS, true},
    {"texture1DGradARB", kTexGrad, fDesk | fLod, s1, true},
    {"texture1DProjGradARB", kTexGrad | tProj, fDesk | fLod, s1, true},
    {"texture2DGradARB", kTexGrad, fDesk | fLod, s2, true},
    {"texture2DProjGradARB", kTexGrad | tProj, fDesk | fLod, s2, true},
    {"texture3DGradARB", kTexGrad, fDesk | fLod, s3, true},
    {"texture3DProjGradARB", kTexGrad | tProj, fDesk | fLod, s3, true},
    {"textureCubeGradARB", kTexGrad, fDesk | fLod, sC, true},
    {"shadow1DGradARB", kTexGrad, fDesk | fLod, s1S, true},
    {"shadow1DProjGradARB", kTexGrad | tProj, fDesk | fLod, s1S, true},
    {"shadow2DGradARB", kTexGrad, fDesk | fLod, s2S, true},
    {"shadow2DProjGradARB", kTexGrad | tProj, fDesk | fLod, s2S, true},
    {"texture2DRectGradARB", kTexGrad, fDesk | fLod, sR, true},
    {"texture2DRectProjGradARB", kTexGrad | tProj, fDesk | fLod, sR, true},
    {"shadow2DRectGradARB", kTexGrad, fDesk | fLod, sRS, true},
    {"shadow2DRectProjGradARB", kTexGrad | tProj, fDesk | fLod, sRS, true},
    // GL_EXT_gpu_shader4 names; they take integer samplers as the older ones do with the extension
    {"shadowCube", kTexImplicit, fDesk | fG4Only, sCS, true},
    {"texture1DGrad", kTexGrad, fDesk | fG4Only, s1, true},
    {"texture1DProjGrad", kTexGrad | tProj, fDesk | fG4Only, s1, true},
    {"texture2DGrad", kTexGrad, fDesk | fG4Only, s2, true},
    {"texture2DProjGrad", kTexGrad | tProj, fDesk | fG4Only, s2, true},
    {"texture3DGrad", kTexGrad, fDesk | fG4Only, s3, true},
    {"texture3DProjGrad", kTexGrad | tProj, fDesk | fG4Only, s3, true},
    {"textureCubeGrad", kTexGrad, fDesk | fG4Only, sC, true},
    {"shadow1DGrad", kTexGrad, fDesk | fG4Only, s1S, true},
    {"shadow1DProjGrad", kTexGrad | tProj, fDesk | fG4Only, s1S, true},
    {"shadow2DGrad", kTexGrad, fDesk | fG4Only, s2S, true},
    {"shadow2DProjGrad", kTexGrad | tProj, fDesk | fG4Only, s2S, true},
    {"texture2DRectGrad", kTexGrad, fDesk | fG4Only, sR, true},
    {"texture2DRectProjGrad", kTexGrad | tProj, fDesk | fG4Only, sR, true},
    {"shadow2DRectGrad", kTexGrad, fDesk | fG4Only, sRS, true},
    {"shadow2DRectProjGrad", kTexGrad | tProj, fDesk | fG4Only, sRS, true},
    {"texture1DArrayGrad", kTexGrad, fDesk | fG4Only, s1A, true},
    {"texture2DArrayGrad", kTexGrad, fDesk | fG4Only, s2A, true},
    {"shadow1DArrayGrad", kTexGrad, fDesk | fG4Only, s1AS, true},
    {"shadow2DArrayGrad", kTexGrad, fDesk | fG4Only, s2AS, true},
    {"shadowCubeGrad", kTexGrad, fDesk | fG4Only, sCS, true},
    {"texture1DOffset", kTexImplicit | tOff, fDesk | fG4Only, s1, true},
    {"texture1DProjOffset", kTexImplicit | tProj | tOff, fDesk | fG4Only, s1, true},
    {"texture1DLodOffset", kTexLod | tOff, fDesk | fG4Only, s1, true},
    {"texture1DProjLodOffset", kTexLod | tProj | tOff, fDesk | fG4Only, s1, true},
    {"texture1DGradOffset", kTexGrad | tOff, fDesk | fG4Only, s1, true},
    {"texture1DProjGradOffset", kTexGrad | tProj | tOff, fDesk | fG4Only, s1, true},
    {"texture2DOffset", kTexImplicit | tOff, fDesk | fG4Only, s2, true},
    {"texture2DProjOffset", kTexImplicit | tProj | tOff, fDesk | fG4Only, s2, true},
    {"texture2DLodOffset", kTexLod | tOff, fDesk | fG4Only, s2, true},
    {"texture2DProjLodOffset", kTexLod | tProj | tOff, fDesk | fG4Only, s2, true},
    {"texture2DGradOffset", kTexGrad | tOff, fDesk | fG4Only, s2, true},
    {"texture2DProjGradOffset", kTexGrad | tProj | tOff, fDesk | fG4Only, s2, true},
    {"texture3DOffset", kTexImplicit | tOff, fDesk | fG4Only, s3, true},
    {"texture3DProjOffset", kTexImplicit | tProj | tOff, fDesk | fG4Only, s3, true},
    {"texture3DLodOffset", kTexLod | tOff, fDesk | fG4Only, s3, true},
    {"texture3DProjLodOffset", kTexLod | tProj | tOff, fDesk | fG4Only, s3, true},
    {"texture3DGradOffset", kTexGrad | tOff, fDesk | fG4Only, s3, true},
    {"texture3DProjGradOffset", kTexGrad | tProj | tOff, fDesk | fG4Only, s3, true},
    {"texture2DRectOffset", kTexImplicit | tOff, fDesk | fG4Only, sR, true},
    {"texture2DRectProjOffset", kTexImplicit | tProj | tOff, fDesk | fG4Only, sR, true},
    {"texture2DRectGradOffset", kTexGrad | tOff, fDesk | fG4Only, sR, true},
    {"texture2DRectProjGradOffset", kTexGrad | tProj | tOff, fDesk | fG4Only, sR, true},
    {"shadow2DRectOffset", kTexImplicit | tOff, fDesk | fG4Only, sRS, true},
    {"shadow2DRectProjOffset", kTexImplicit | tProj | tOff, fDesk | fG4Only, sRS, true},
    {"shadow2DRectGradOffset", kTexGrad | tOff, fDesk | fG4Only, sRS, true},
    {"shadow2DRectProjGradOffset", kTexGrad | tProj | tOff, fDesk | fG4Only, sRS, true},
    {"shadow1DOffset", kTexImplicit | tOff, fDesk | fG4Only, s1S, true},
    {"shadow1DProjOffset", kTexImplicit | tProj | tOff, fDesk | fG4Only, s1S, true},
    {"shadow1DLodOffset", kTexLod | tOff, fDesk | fG4Only, s1S, true},
    {"shadow1DProjLodOffset", kTexLod | tProj | tOff, fDesk | fG4Only, s1S, true},
    {"shadow1DGradOffset", kTexGrad | tOff, fDesk | fG4Only, s1S, true},
    {"shadow1DProjGradOffset", kTexGrad | tProj | tOff, fDesk | fG4Only, s1S, true},
    {"shadow2DOffset", kTexImplicit | tOff, fDesk | fG4Only, s2S, true},
    {"shadow2DProjOffset", kTexImplicit | tProj | tOff, fDesk | fG4Only, s2S, true},
    {"shadow2DLodOffset", kTexLod | tOff, fDesk | fG4Only, s2S, true},
    {"shadow2DProjLodOffset", kTexLod | tProj | tOff, fDesk | fG4Only, s2S, true},
    {"shadow2DGradOffset", kTexGrad | tOff, fDesk | fG4Only, s2S, true},
    {"shadow2DProjGradOffset", kTexGrad | tProj | tOff, fDesk | fG4Only, s2S, true},
    {"texture1DArrayOffset", kTexImplicit | tOff, fDesk | fG4Only, s1A, true},
    {"texture1DArrayLodOffset", kTexLod | tOff, fDesk | fG4Only, s1A, true},
    {"texture1DArrayGradOffset", kTexGrad | tOff, fDesk | fG4Only, s1A, true},
    {"texture2DArrayOffset", kTexImplicit | tOff, fDesk | fG4Only, s2A, true},
    {"texture2DArrayLodOffset", kTexLod | tOff, fDesk | fG4Only, s2A, true},
    {"texture2DArrayGradOffset", kTexGrad | tOff, fDesk | fG4Only, s2A, true},
    {"shadow1DArrayOffset", kTexImplicit | tOff, fDesk | fG4Only, s1AS, true},
    {"shadow1DArrayLodOffset", kTexLod | tOff, fDesk | fG4Only, s1AS, true},
    {"shadow1DArrayGradOffset", kTexGrad | tOff, fDesk | fG4Only, s1AS, true},
    {"shadow2DArrayOffset", kTexImplicit | tOff, fDesk | fG4Only, s2AS, true},
    {"shadow2DArrayGradOffset", kTexGrad | tOff, fDesk | fG4Only, s2AS, true},
    {"texture", kTexImplicit, f130, sRect | sPlain | sC | sCA | sCAS | sArr | s1S | s2S | sCS | s1AS | s2AS, false},
    {"textureProj", kTexImplicit | tProj, f130, sProjR, false},
    {"textureLod", kTexLod, f130, sPlain | sC | sCA | sArr | s1S | s2S | s1AS, false},
    {"textureOffset", kTexImplicit | tOff, f130, sRect | sPlain | sArr | s1S | s2S | s1AS, false},
    {"textureProjOffset", kTexImplicit | tProj | tOff, f130, sProjR, false},
    {"textureLodOffset", kTexLod | tOff, f130, sPlain | sArr | s1S | s2S | s1AS, false},
    {"textureProjLod", kTexLod | tProj, f130, sProj, false},
    {"textureProjLodOffset", kTexLod | tProj | tOff, f130, sProj, false},
    {"textureGrad", kTexGrad, f130, sRect | sPlain | sC | sCA | sArr | s1S | s2S | sCS | s1AS | s2AS, false},
    {"textureGradOffset", kTexGrad | tOff, f130, sRect | sPlain | sArr | s1S | s2S | s1AS | s2AS, false},
    {"textureProjGrad", kTexGrad | tProj, f130, sProjR, false},
    {"textureProjGradOffset", kTexGrad | tProj | tOff, f130, sProjR, false},
};

// Fetches, queries and gathers
struct TexelFn {
    const char* name;
    In in;
    uint32_t samps;
    uint32_t flags;
};
constexpr TexelFn kTexelFns[] = {
    {"texelFetch1D", In::kTexelFetch, s1, fDesk | fG4Only},
    {"texelFetch1DOffset", In::kTexelFetchOffset, s1, fDesk | fG4Only},
    {"texelFetch2D", In::kTexelFetch, s2, fDesk | fG4Only},
    {"texelFetch2DOffset", In::kTexelFetchOffset, s2, fDesk | fG4Only},
    {"texelFetch3D", In::kTexelFetch, s3, fDesk | fG4Only},
    {"texelFetch3DOffset", In::kTexelFetchOffset, s3, fDesk | fG4Only},
    {"texelFetch2DRect", In::kTexelFetch, sR, fDesk | fG4Only},
    {"texelFetch2DRectOffset", In::kTexelFetchOffset, sR, fDesk | fG4Only},
    {"texelFetch1DArray", In::kTexelFetch, s1A, fDesk | fG4Only},
    {"texelFetch1DArrayOffset", In::kTexelFetchOffset, s1A, fDesk | fG4Only},
    {"texelFetch2DArray", In::kTexelFetch, s2A, fDesk | fG4Only},
    {"texelFetch2DArrayOffset", In::kTexelFetchOffset, s2A, fDesk | fG4Only},
    {"texelFetchBuffer", In::kTexelFetch, sBuf, fDesk | fG4Only},
    {"textureSize1D", In::kTexSize, s1, fDesk | fG4Only},
    {"textureSize2D", In::kTexSize, s2, fDesk | fG4Only},
    {"textureSize3D", In::kTexSize, s3, fDesk | fG4Only},
    {"textureSizeCube", In::kTexSize, sC, fDesk | fG4Only},
    {"textureSize1DArray", In::kTexSize, s1A, fDesk | fG4Only},
    {"textureSize2DArray", In::kTexSize, s2A, fDesk | fG4Only},
    {"textureSize2DRect", In::kTexSize, sR, fDesk | fG4Only},
    {"textureSizeBuffer", In::kTexSize, sBuf, fDesk | fG4Only},
    {"texelFetch", In::kTexelFetch, sPlain | sArr | sMs | sR | sBuf, f130},
    {"texelFetchOffset", In::kTexelFetchOffset, sPlain | sArr | sR, f130},
    {"textureSize", In::kTexSize, sPlain | sC | sCA | sCAS | sArr | s1S | s2S | sCS | s1AS | s2AS | sMs | sRect | sBuf, f130},
    {"textureSamples", In::kTexSamples, sMs, fDesk | fTexSmp},
    {"textureQueryLevels", In::kTexLevels, sPlain | sC | sCA | sCAS | sArr | s1S | s2S | sCS | s1AS | s2AS, fDesk | fLevels},
    {"textureQueryLOD", In::kTexLodq, sPlain | sC | sCA | sCAS | sArr | s1S | s2S | sCS | s1AS | s2AS, fDesk | fFrag | fLodq},
    {"textureGather", In::kTexGather, s2 | s2A | sC | sCA | sGather5 | sCS | sCAS, fDesk | fGather},
    {"textureGatherOffset", In::kTexGatherOffset, s2 | s2A | sGather5, fDesk | fGather},
    {"textureGatherOffsets", In::kTexGatherOffsets, s2 | s2A | sGather5, fDesk | fGather | fGs5},
};

bool is_out(P p) { return p == pGO || p == pGIO || p == pGUO; }
bool uses_n(P p) { return is_out(p) || p == pG || p == pGB || p == pGI || p == pGU || p == pVN || p == pIN || p == pUN || p == pBN; }
bool uses_m(P p) { return p == pM || p == pMT || p == pMR || p == pMC || p == pMS; }

Type concrete(P p, uint8_t n, uint8_t c, uint8_t r) {
    switch (p) {
    case pVoid: return mk(Base::kVoid);
    case pF: return mk(Base::kFloat);
    case pB: return mk(Base::kBool);
    case pV2: return mk(Base::kFloat, 2);
    case pV3: return mk(Base::kFloat, 3);
    case pV4: return mk(Base::kFloat, 4);
    case pG: case pGO: case pVN: return mk(Base::kFloat, n);
    case pIN: case pGI: case pGIO: return mk(Base::kInt, n);
    case pI: return mk(Base::kInt);
    case pUN: case pGU: case pGUO: return mk(Base::kUint, n);
    case pU: return mk(Base::kUint);
    case pBN: case pGB: return mk(Base::kBool, n);
    case pM: return mk(Base::kFloat, r, c);
    case pMT: return mk(Base::kFloat, c, r);
    case pMR: return mk(Base::kFloat, r);
    case pMC: return mk(Base::kFloat, c);
    case pMS: return c == r ? mk(Base::kFloat, r, c) : mk(Base::kVoid);
    case pA: return mk(Base::kAtomic);
    }
    return mk(Base::kVoid);
}

// The same for GLSL ES 3.00 and 3.10, whose functions come without extensions
const char* es3_unavailable(const Shader& sh, uint32_t flags) {
    constexpr uint32_t kNever = fGeom | fG4Only | fVote | f460 | fDerCtl | fTexSmp | fLodq | fLevels | fCtrOps | fLod | fVert;
    constexpr uint32_t k310 = f310 | fSel | fComp | fSync | fMem | fBar | fCtr | fGather;
    const bool noise = (flags & fDesk) && !(flags & (f120 | f140 | f150 | fBits | fPack | fGather));
    if ((flags & kNever) || noise || ((flags & fGs5) && !(flags & (f310 | fPack)))) return "is not available in GLSL ES";
    if ((flags & k310) && sh.es3 < 310) return "requires GLSL ES 3.10";
    if ((flags & (fComp | fSync)) && sh.stage != Stage::kCompute) return "is only available in compute shaders";
    if ((flags & fFrag) && sh.stage != Stage::kFragment) return "is only available in fragment shaders";
    return nullptr;
}

const char* unavailable(const Shader& sh, uint32_t flags, const uint32_t* exts) {
    if (sh.es3) return es3_unavailable(sh, flags);
    if ((flags & fSel) && (sh.es || (sh.version < 450 && !exts[kExtEs31]))) return "for integers requires '#extension GL_ARB_ES3_1_compatibility'";
    const bool v13 = !sh.es && sh.version >= 130;
    if ((flags & fComp) && sh.stage != Stage::kCompute) return "is only available in compute shaders";
    if ((flags & fSync) && sh.stage != Stage::kCompute && sh.stage != Stage::kTessCtrl) return "is only available in compute and tessellation control shaders";
    if ((flags & fBar) ? !exts[kExtSsbo] && !exts[kExtCompute] && !exts[kExtImages] && !exts[kExtCounters]
                       : (flags & fMem) && !exts[kExtSsbo] && !exts[kExtCompute])
        return "requires '#extension GL_ARB_shader_storage_buffer_object'";
    if ((flags & fCtr) && !exts[kExtCounters]) return "requires '#extension GL_ARB_shader_atomic_counters'";
    if ((flags & fCtrOps) && !exts[kExtCounterOps]) return "requires '#extension GL_ARB_shader_atomic_counter_ops'";
    if ((flags & fGeom) && sh.stage != Stage::kGeometry) return "is only available in geometry shaders";
    if ((flags & fDesk) && sh.es) return "is not available in GLSL ES";
    const bool g4 = exts[kExtGpuShader4];
    if ((flags & fG4Only) && !g4) return "requires '#extension GL_EXT_gpu_shader4'";
    if ((flags & f130) && !v13 && !((flags & fG4) && g4)) return "requires GLSL 1.30";
    if ((flags & fArr) && !v13 && !exts[kExtTexArray] && !(g4 && sh.opt.texture_array)) return "requires '#extension GL_EXT_texture_array'";
    if ((flags & f120) && (sh.es || sh.version < 120)) return "requires GLSL 1.20";
    if ((flags & f140) && (sh.es || sh.version < 140)) return "requires GLSL 1.40";
    if ((flags & f150) && (sh.es || sh.version < 150)) return "requires GLSL 1.50";
    if ((flags & f460) && (sh.es || sh.version < 460)) return "requires GLSL 4.60";
    if ((flags & fDerCtl) && !exts[kExtDerivControl]) return "requires '#extension GL_ARB_derivative_control'";
    if ((flags & fTexSmp) && !exts[kExtTexSamples]) return "requires '#extension GL_ARB_shader_texture_image_samples'";
    if ((flags & fVote) && !exts[kExtGroupVote]) return "requires '#extension GL_ARB_shader_group_vote'";
    if ((flags & fFrag) && sh.stage != Stage::kFragment) return "is only available in fragment shaders";
    if ((flags & fLod) && !exts[kExtTexLod]) return "requires '#extension GL_ARB_shader_texture_lod'";
    const bool gs5 = exts[kExtGpuShader5];
    if ((flags & fGs5) && !(flags & fPack) && !gs5) return "requires '#extension GL_ARB_gpu_shader5'";
    if ((flags & fBits) && !exts[kExtBitEnc] && !gs5) return "requires '#extension GL_ARB_shader_bit_encoding'";
    if ((flags & fPack) && !exts[kExtPacking] && !((flags & fGs5) && gs5)) return "requires '#extension GL_ARB_shading_language_packing'";
    if ((flags & fGather) && !exts[kExtTexGather] && !gs5) return "requires '#extension GL_ARB_texture_gather'";
    if ((flags & fLodq) && !exts[kExtTexLodq]) return "requires '#extension GL_ARB_texture_query_lod'";
    if ((flags & fLevels) && !exts[kExtTexLevels]) return "requires '#extension GL_ARB_texture_query_levels'";
    if ((flags & fVert) && sh.stage != Stage::kVertex && !v13 && !exts[kExtTexLod] && !g4) return "is only available in vertex shaders";
    if ((flags & fDeriv) && sh.es && !exts[kExtDerivatives]) return "requires GL_OES_standard_derivatives";
    return nullptr;
}


// Matches the arguments against n parameters: 0 no match, 1 match with the needed conversions in mask
bool match_args(const Type* params, const Type* args, uint32_t n, bool conv, bool i2u, uint8_t& mask) {
    mask = 0;
    for (uint32_t i = 0; i < n; ++i) {
        if (params[i] == args[i]) continue;
        if (!conv || !conv_ok(args[i], params[i], i2u)) return false;
        mask |= static_cast<uint8_t>(1u << i);
    }
    return true;
}

constexpr struct {
    const char* name;
    In in;
} kImageFns[] = {
    {"imageLoad", In::kImageLoad}, {"imageStore", In::kImageStore}, {"imageSize", In::kImageSize}, {"imageSamples", In::kImageSamples},
    {"imageAtomicAdd", In::kImageAdd},
    {"imageAtomicMin", In::kImageMin}, {"imageAtomicMax", In::kImageMax}, {"imageAtomicAnd", In::kImageAnd}, {"imageAtomicOr", In::kImageOr},
    {"imageAtomicXor", In::kImageXor}, {"imageAtomicExchange", In::kImageExchange}, {"imageAtomicCompSwap", In::kImageCompSwap},
};

// Resolves an image function; result as resolve_builtin()
int resolve_image(const Shader& sh, const char* name, const Type* args, uint32_t n, const uint32_t* exts, BuiltinMatch& out, const char** msg) {
    for (const auto& f : kImageFns) {
        if (!str_eq(f.name, name)) continue;
        if (sh.es3 && f.in > In::kImageSize) return *msg = "is not available in GLSL ES", -3;
        const uint32_t need = f.in == In::kImageSize ? kExtImageSize : f.in == In::kImageSamples ? kExtTexSamples : kExtImages;
        if (!exts[need]) {
            *msg = need == kExtImages      ? "requires '#extension GL_ARB_shader_image_load_store'"
                   : need == kExtImageSize ? "requires '#extension GL_ARB_shader_image_size'"
                                           : "requires '#extension GL_ARB_shader_texture_image_samples'";
            return -3;
        }
        if (!n || args[0].base != Base::kImage || args[0].arr()) return -1;
        const Type& im = args[0];
        const uint8_t nc = image_coords(im.samp);
        const bool ms = im.samp == Samp::k2DMS || im.samp == Samp::k2DMSArray;
        uint32_t np = 0;
        out.params[np++] = im, out.in = f.in, out.conv_mask = 0;
        if (f.in == In::kImageSize) {
            out.ret = mk(Base::kInt, im.samp == Samp::kCube ? 2 : nc);
        } else if (f.in == In::kImageSamples) {
            if (!ms) return -1;
            out.ret = mk(Base::kInt);
        } else {
            out.params[np++] = mk(Base::kInt, nc);
            if (ms) out.params[np++] = mk(Base::kInt);
            if (is_image_atomic(f.in)) {
                if (im.ret == Base::kFloat && (f.in != In::kImageExchange || (sh.version < 450 && !exts[kExtEs31]))) return -1;
                out.params[np++] = out.ret = mk(im.ret);
                if (f.in == In::kImageCompSwap) out.params[np++] = mk(im.ret);
            } else if (f.in == In::kImageStore) {
                out.params[np++] = mk(im.ret, 4), out.ret = mk(Base::kVoid);
            } else {
                out.ret = mk(im.ret, 4);
            }
        }
        out.n = np;
        if (np != n) return -1;
        for (uint32_t i = 0; i < n; ++i)
            if (out.params[i] != args[i]) return -1;
        return 1;
    }
    return 0;
}

// Resolves a texture function; result as resolve_builtin()
int resolve_texture(const Shader& sh, const char* name, const Type* args, uint32_t n, bool allow_conv,
                    const uint32_t* exts, BuiltinMatch& out, const char** msg) {
    bool named = false;
    const bool samp = n && args[0].base == Base::kSampler && !args[0].arr();
    const Samp sk = samp ? args[0].samp : Samp::k2D;
    const SampShape ss = samp_shape(sk);
    const bool cube = ss.dims == 3 && sk != Samp::k3D, ref_arg = sk == Samp::kCubeArrayShadow; // the reference is an argument of its own
    // The functions come with the types in GL_ARB_texture_cube_map_array, whatever the version
    const bool gather5 = exts[kExtGpuShader5] || sh.es3 >= 310; // more forms of the gathers
    const uint32_t skip = samp && (sk == Samp::kCubeArray || ref_arg) ? f130 : 0;
    auto finish = [&](In in, const Type& ret, uint32_t np) {
        for (int pass = 0; pass < (allow_conv ? 2 : 1); ++pass)
            if (np == n && match_args(out.params, args, n, pass, exts[kExtGpuShader5], out.conv_mask)) {
                out.in = in, out.ret = ret, out.n = n;
                return true;
            }
        return false;
    };
    for (const TexelFn& f : kTexelFns) {
        if (!str_eq(f.name, name)) continue;
        named = true;
        const bool ms = samp && (sMs & sb(sk)); // these types come with their extension
        if (const char* u = unavailable(sh, ms ? f.flags & (fDesk | fTexSmp) : f.flags & ~skip, exts)) {
            *msg = u;
            return -3;
        }
        const bool gather = is_gather(f.in);
        if (!samp || !(f.samps & sb(sk)) || (gather && !gather5 && (f.in == In::kTexGatherOffsets || ((sGather5 | sCS | sCAS) & sb(sk))))) continue;
        const uint8_t nc = static_cast<uint8_t>((cube ? 2 : ss.dims) + ss.array);
        uint32_t np = 0;
        out.params[np++] = args[0];
        if (f.in >= In::kTexLevels) {
            const bool lodq = f.in == In::kTexLodq;
            if (f.in != In::kTexLevels) out.params[np++] = mk(Base::kFloat, static_cast<uint8_t>(ss.dims + (ss.array && !lodq)));
            if (gather && ss.shadow) out.params[np++] = mk(Base::kFloat);
            if (f.in == In::kTexGatherOffset) out.params[np++] = mk(Base::kInt, 2);
            if (f.in == In::kTexGatherOffsets) out.params[np++] = mk(Base::kInt, 2).array_of(4);
            const Type ret = f.in == In::kTexLevels ? mk(Base::kInt) : lodq ? mk(Base::kFloat, 2) : mk(args[0].ret, 4);
            if (finish(f.in, ret, np)) return 1;
            if (!gather || ss.shadow || !gather5) continue;
            out.params[np++] = mk(Base::kInt); // the component
            if (finish(f.in, ret, np)) return 1;
            continue;
        }
        if (f.in == In::kTexSamples) {
            if (finish(f.in, mk(Base::kInt), np)) return 1;
            continue;
        }
        if (f.in != In::kTexSize) out.params[np++] = mk(Base::kInt, nc);
        const bool levels = !ms && !((sRect | sBuf) & sb(sk));
        if (levels || (ms && f.in != In::kTexSize)) out.params[np++] = mk(Base::kInt); // level of detail or sample
        if (f.in == In::kTexelFetchOffset) out.params[np++] = mk(Base::kInt, ss.dims);
        if (finish(f.in, f.in == In::kTexSize ? mk(Base::kInt, nc) : mk(args[0].ret, 4), np)) return 1;
    }
    for (const TexFn& f : kTexFns) {
        if (!str_eq(f.name, name) || (f.old && sh.es3)) continue;
        named = true;
        if (const char* u = unavailable(sh, f.flags & ~skip, exts)) {
            *msg = u;
            return -3;
        }
        if (!samp || !(f.samps & sb(sk)) || (f.old && args[0].ret != Base::kFloat && !exts[kExtGpuShader4])) continue;
        const bool proj = f.form & tProj, off = f.form & tOff;
        const uint8_t mode = f.form & 3;
        // 1D shadow coordinates leave .y unused; projective 1D and 2D lookups also take a vec4 with q in .w
        const uint8_t nc = static_cast<uint8_t>((sk == Samp::k1DShadow ? 2 : ss.dims) + ss.array + (ss.shadow && !ref_arg));
        for (uint8_t q = proj ? static_cast<uint8_t>(nc + 1) : nc; q <= (proj ? 4 : nc); q = proj && q < 4 ? 4 : 5) {
            uint32_t np = 0;
            out.params[np++] = args[0], out.params[np++] = mk(Base::kFloat, q);
            if (mode == kTexLod || ref_arg) out.params[np++] = mk(Base::kFloat);
            if (mode == kTexGrad) out.params[np] = out.params[np + 1] = mk(Base::kFloat, ss.dims), np += 2;
            if (off) out.params[np++] = mk(Base::kInt, ss.dims);
            const Type ret = ss.shadow && !f.old ? mk(Base::kFloat) : mk(args[0].ret, 4);
            const uint32_t in = static_cast<uint32_t>(In::kTex) + f.form;
            if (finish(static_cast<In>(in), ret, np)) return 1;
            // The optional bias argument; rectangles have no mipmaps, 2D array shadow lookups no room for it
            if (mode != kTexImplicit || sk == Samp::k2DRect || sk == Samp::k2DRectShadow || sk == Samp::k2DArrayShadow || ref_arg) continue;
            out.params[np++] = mk(Base::kFloat);
            if (!finish(static_cast<In>(in + kTexBias), ret, np)) continue;
            if (sh.stage == Stage::kFragment) return 1;
            *msg = "takes a bias only in fragment shaders";
            return -3;
        }
    }
    return named ? -1 : 0;
}

// Built-in variable semantics
struct BiVar {
    const char* name;
    Bi bi;
    uint8_t stage; // bit per Stage
    uint8_t loc;
    bool ro;
};
constexpr uint8_t bVs = 1, bFs = 2, bCs = 4, bGs = 8, bTc = 16, bTe = 32, bOut = bVs | bGs | bTe, bIn = bGs | bTc | bTe; // BiVar::stage
constexpr BiVar kBiVars[] = {
    {"gl_Position", Bi::kPosition, bOut, 0, false},
    {"gl_PointSize", Bi::kPointSize, bOut, 0, false},
    {"gl_ClipVertex", Bi::kClipVertex, bOut, 0, false},
    {"gl_FrontColor", Bi::kFrontColor, bOut, 0, false},
    {"gl_BackColor", Bi::kBackColor, bOut, 0, false},
    {"gl_FrontSecondaryColor", Bi::kFrontSecondaryColor, bOut, 0, false},
    {"gl_BackSecondaryColor", Bi::kBackSecondaryColor, bOut, 0, false},
    {"gl_TexCoord", Bi::kTexCoord, bOut | bFs, 0, false},
    {"gl_FogFragCoord", Bi::kFogFragCoord, bOut | bFs, 0, false},
    {"gl_Vertex", Bi::kAttrib, bVs, 0, true},
    {"gl_Normal", Bi::kAttrib, bVs, 2, true},
    {"gl_Color", Bi::kAttrib, bVs, 3, true},
    {"gl_SecondaryColor", Bi::kAttrib, bVs, 4, true},
    {"gl_FogCoord", Bi::kAttrib, bVs, 5, true},
    {"gl_MultiTexCoord0", Bi::kAttrib, bVs, 8, true},
    {"gl_MultiTexCoord1", Bi::kAttrib, bVs, 9, true},
    {"gl_MultiTexCoord2", Bi::kAttrib, bVs, 10, true},
    {"gl_MultiTexCoord3", Bi::kAttrib, bVs, 11, true},
    {"gl_MultiTexCoord4", Bi::kAttrib, bVs, 12, true},
    {"gl_MultiTexCoord5", Bi::kAttrib, bVs, 13, true},
    {"gl_MultiTexCoord6", Bi::kAttrib, bVs, 14, true},
    {"gl_MultiTexCoord7", Bi::kAttrib, bVs, 15, true},
    {"gl_InstanceIDARB", Bi::kInstanceId, bVs, 0, true},
    {"gl_InstanceIDEXT", Bi::kInstanceId, bVs, 0, true}, // GL_EXT_draw_instanced
    {"gl_InstanceID", Bi::kInstanceId, bVs, 0, true}, // ARB_draw_instanced allows both names
    {"gl_VertexID", Bi::kVertexId, bVs, 0, true},
    {"gl_BaseVertexARB", Bi::kDrawParam, bVs, 0, true},
    {"gl_BaseInstanceARB", Bi::kDrawParam, bVs, 0, true},
    {"gl_DrawIDARB", Bi::kDrawParam, bVs, 0, true},
    {"gl_BaseVertex", Bi::kDrawParam, bVs, 0, true},
    {"gl_BaseInstance", Bi::kDrawParam, bVs, 0, true},
    {"gl_DrawID", Bi::kDrawParam, bVs, 0, true},
    {"gl_ClipDistance", Bi::kClipDistance, bOut, 0, false},
    {"gl_ClipDistance", Bi::kClipDistance, bFs, 0, true},
    {"gl_CullDistance", Bi::kCullDistance, bOut, 0, false},
    {"gl_CullDistance", Bi::kCullDistance, bFs, 0, true},
    {"gl_PrimitiveIDIn", Bi::kPrimitiveIdIn, bGs, 0, true},
    {"gl_PrimitiveID", Bi::kPrimitiveId, bGs, 0, false},
    {"gl_PrimitiveID", Bi::kPrimitiveId, bFs, 0, true},
    {"gl_Layer", Bi::kLayer, bVs | bGs, 0, false},
    {"gl_Layer", Bi::kLayer, bFs, 0, true},
    {"gl_ViewportIndex", Bi::kViewport, bVs | bGs, 0, false},
    {"gl_ViewportIndex", Bi::kViewport, bFs, 0, true},
    {"gl_PerVertex.gl_Position", Bi::kPosition, bIn, 0, true},
    {"gl_PerVertex.gl_PointSize", Bi::kPointSize, bIn, 0, true},
    {"gl_PerVertex.gl_ClipDistance", Bi::kClipDistance, bIn, 0, true},
    {"gl_PerVertex.gl_CullDistance", Bi::kCullDistance, bIn, 0, true},
    {"gl_PerVertex.gl_ClipVertex", Bi::kClipVertex, bIn, 0, true},
    {"gl_PerVertex.gl_FrontColor", Bi::kFrontColor, bIn, 0, true},
    {"gl_PerVertex.gl_BackColor", Bi::kBackColor, bIn, 0, true},
    {"gl_PerVertex.gl_FrontSecondaryColor", Bi::kFrontSecondaryColor, bIn, 0, true},
    {"gl_PerVertex.gl_BackSecondaryColor", Bi::kBackSecondaryColor, bIn, 0, true},
    {"gl_PerVertex.gl_TexCoord", Bi::kTexCoord, bIn, 0, true},
    {"gl_PerVertex.gl_FogFragCoord", Bi::kFogFragCoord, bIn, 0, true},
    {"gl_PrimitiveID", Bi::kPrimitiveIdIn, bTc | bTe, 0, true},
    {"gl_PatchVerticesIn", Bi::kPatchVertices, bTc | bTe, 0, true},
    {"gl_InvocationID", Bi::kInvocationId, bTc | bGs, 0, true},
    {"gl_TessCoord", Bi::kTessCoord, bTe, 0, true},
    {"gl_TessLevelOuter", Bi::kTessOuter, bTc | bTe, 0, true}, // outputs of control shaders are not read-only
    {"gl_TessLevelInner", Bi::kTessInner, bTc | bTe, 0, true},
    {"gl_NumWorkGroups", Bi::kNumGroups, bCs, 0, true},
    {"gl_WorkGroupSize", Bi::kGroupSize, bCs, 0, true},
    {"gl_WorkGroupID", Bi::kGroupId, bCs, 0, true},
    {"gl_LocalInvocationID", Bi::kLocalId, bCs, 0, true},
    {"gl_GlobalInvocationID", Bi::kGlobalId, bCs, 0, true},
    {"gl_LocalInvocationIndex", Bi::kLocalIndex, bCs, 0, true},
    {"gl_FragCoord", Bi::kFragCoord, bFs, 0, true},
    {"gl_FrontFacing", Bi::kFrontFacing, bFs, 0, true},
    {"gl_PointCoord", Bi::kPointCoord, bFs, 0, true},
    {"gl_FragColor", Bi::kFragColor, bFs, 0, false},
    {"gl_FragData", Bi::kFragData, bFs, 0, false},
    {"gl_FragDepth", Bi::kFragDepth, bFs, 0, false},
    {"gl_SampleID", Bi::kSampleId, bFs, 0, true},
    {"gl_SamplePosition", Bi::kSamplePos, bFs, 0, true},
    {"gl_SampleMask", Bi::kSampleMask, bFs, 0, false},
    {"gl_SampleMaskIn", Bi::kSampleMaskIn, bFs, 0, true},
    {"gl_HelperInvocation", Bi::kHelper, bFs, 0, true},
    {"gl_Color", Bi::kColor, bFs, 0, true},
    {"gl_SecondaryColor", Bi::kSecondaryColor, bFs, 0, true},
};

void line(Str& s, const char* a, uint32_t v) { s << a << v << ";\n"; }

void prelude_compute(Str& s) {
    s << "uvec3 gl_NumWorkGroups;\nconst uvec3 gl_WorkGroupSize = uvec3(0u);\nuvec3 gl_WorkGroupID;\nuvec3 gl_LocalInvocationID;\n"
         "uvec3 gl_GlobalInvocationID;\nuint gl_LocalInvocationIndex;\n";
}

} // namespace

int resolve_builtin(const Shader& sh, const char* name, const Type* args, uint32_t n, bool allow_conv,
                    const uint32_t* exts, BuiltinMatch& out, const char** msg) {
    if (const int r = resolve_texture(sh, name, args, n, allow_conv, exts, out, msg)) return r;
    if (const int r = resolve_image(sh, name, args, n, exts, out, msg)) return r;
    bool named = false, many = false;
    const char* why = nullptr;
    const bool i2u = exts[kExtGpuShader5];
    Vec<BuiltinMatch> found;
    for (int pass = 0; pass < (allow_conv ? 2 : 1) && found.empty(); ++pass) {
        for (const Fn& f : kFns) {
            if (!str_eq(f.name, name)) continue;
            named = true;
            if (f.np != n) continue;
            // genType patterns include the scalar (N = 1), vecN patterns start at 2
            auto gen = [](P p) { return p == pG || p == pGI || p == pGU || p == pGB; };
            bool gn = uses_n(f.ret), gm = uses_m(f.ret), g1 = gen(f.ret);
            for (uint8_t i = 0; i < f.np; ++i) gn |= uses_n(f.p[i]), gm |= uses_m(f.p[i]), g1 |= gen(f.p[i]);
            for (uint8_t nn = gn ? (g1 ? 1 : 2) : 1; nn <= (gn ? 4 : 1); ++nn)
                for (uint8_t c = gm ? 2 : 1; c <= (gm ? 4 : 1); ++c)
                    for (uint8_t r = gm ? 2 : 1; r <= (gm ? 4 : 1); ++r) {
                        BuiltinMatch b;
                        b.in = f.in, b.ret = concrete(f.ret, nn, c, r), b.n = f.np, b.conv_mask = 0;
                        bool ok = true;
                        for (uint8_t i = 0; i < f.np && ok; ++i) {
                            const Type pt = b.params[i] = concrete(f.p[i], nn, c, r);
                            if (pt == args[i]) continue;
                            if (pass && !is_out(f.p[i]) && conv_ok(args[i], pt, i2u)) b.conv_mask |= static_cast<uint8_t>(1u << i);
                            else ok = false;
                        }
                        // The same concrete signature may come from two patterns, e.g. mod(g, f) with N = 1
                        for (const BuiltinMatch& o : found) {
                            bool same = o.in == b.in;
                            for (uint8_t i = 0; i < f.np && same; ++i) same = o.params[i] == b.params[i];
                            ok &= !same;
                        }
                        if (!ok) continue;
                        const bool fixed = f.in == In::kFtransform && !sh.es && !sh.compat();
                        const bool vonly = f.in == In::kFtransform && sh.stage != Stage::kVertex;
                        if (const char* u = vonly ? "is only available in vertex shaders" : fixed ? "requires a compatibility context in GLSL 1.40" : unavailable(sh, f.flags, exts)) {
                            why = u;
                            continue;
                        }
                        if (!found.push(b)) return -1;
                    }
        }
    }
    // GLSL 4.00: the one that converts fewer arguments than, and none besides those of, every other one
    for (const BuiltinMatch& b : found) {
        bool best = found.size() == 1 || i2u;
        for (const BuiltinMatch& o : found) best = best && (&o == &b || (b.conv_mask != o.conv_mask && !(b.conv_mask & ~o.conv_mask)));
        if (best) return out = b, 1;
        many = true;
    }
    if (many) return -2;
    if (why) {
        *msg = why;
        return -3;
    }
    return named ? -1 : 0;
}

bool is_builtin_fn(const Shader& sh, const char* name) {
    auto known = [&](const char* n, uint32_t flags) { return str_eq(n, name) && (!sh.es3 || !es3_unavailable(sh, flags)); };
    for (const Fn& f : kFns)
        if (known(f.name, f.flags)) return true;
    for (const TexFn& f : kTexFns)
        if (known(f.name, f.old ? f.flags | fLod : f.flags)) return true;
    for (const TexelFn& f : kTexelFns)
        if (known(f.name, f.flags)) return true;
    for (const auto& f : kImageFns)
        if (known(f.name, f.in > In::kImageSize ? fVote : f310)) return true;
    return false;
}

bool intrin_const_foldable(In in) {
    if (is_texture(in) || is_image(in) || is_emit(in) || is_interpolate(in) || has_effects(in) || out_args(in) != kNone) return false;
    switch (in) {
    case In::kBufLen: case In::kCounterRead:
    case In::kFtransform:
    case In::kNoise1: case In::kNoise2: case In::kNoise3: case In::kNoise4:
        return false;
    default: return true;
    }
}

Bi builtin_var(const Shader& sh, const char* name, uint32_t& loc, bool& readonly) {
    const uint8_t st = static_cast<uint8_t>(1u << static_cast<uint32_t>(sh.stage));
    for (const BiVar& v : kBiVars)
        if ((v.stage & st) && str_eq(v.name, name)) {
            loc = v.bi == Bi::kDrawParam ? kNone : v.loc, readonly = v.ro;
            return v.bi;
        }
    loc = kNone, readonly = false;
    return Bi::kState;
}

namespace {
void prelude_fixed(Str& s);

// GLSL ES 3.00 and 3.10, section 7
void prelude_es3(const Shader& sh, Str& s) {
    const Options& o = sh.opt;
    line(s, "const mediump int gl_MaxVertexAttribs = ", o.max_vertex_attribs);
    line(s, "const mediump int gl_MaxVertexUniformVectors = ", stage_uniform_components(o) / 4);
    line(s, "const mediump int gl_MaxVertexOutputVectors = ", o.max_varying_vec4s);
    line(s, "const mediump int gl_MaxFragmentInputVectors = ", o.max_varying_vec4s);
    line(s, "const mediump int gl_MaxVertexTextureImageUnits = ", o.max_vertex_texture_units);
    line(s, "const mediump int gl_MaxCombinedTextureImageUnits = ", o.max_combined_texture_units);
    line(s, "const mediump int gl_MaxTextureImageUnits = ", o.max_texture_image_units);
    line(s, "const mediump int gl_MaxFragmentUniformVectors = ", stage_uniform_components(o) / 4);
    line(s, "const mediump int gl_MaxDrawBuffers = ", o.max_draw_buffers);
    s << "const mediump int gl_MinProgramTexelOffset = " << o.min_texel_offset << ";\nconst mediump int gl_MaxProgramTexelOffset = " << o.max_texel_offset
      << ";\nstruct gl_DepthRangeParameters { highp float near; highp float far; highp float diff; };\nuniform gl_DepthRangeParameters gl_DepthRange;\n";
    if (sh.es3 >= 310) {
        auto stages = [&](const char* what, const uint32_t (&v)[kStages], uint32_t all) {
            constexpr const char* kStage[] = {"Vertex", "Fragment", "Compute"}; // by Stage
            for (uint32_t k = 0; k < 3; ++k) {
                s << "const mediump int gl_Max" << kStage[k] << what;
                line(s, " = ", v[k]);
            }
            s << "const mediump int gl_MaxCombined" << what;
            line(s, " = ", all);
        };
        stages("AtomicCounters", o.max_counters, o.max_combined_counters);
        stages("AtomicCounterBuffers", o.max_counter_buffers, o.max_combined_counter_buffers);
        stages("ImageUniforms", o.max_images, o.max_combined_images);
        line(s, "const mediump int gl_MaxAtomicCounterBindings = ", o.max_counter_bindings);
        line(s, "const mediump int gl_MaxAtomicCounterBufferSize = ", o.max_counter_buffer_size);
        line(s, "const mediump int gl_MaxImageUnits = ", o.max_image_units);
        line(s, "const mediump int gl_MaxCombinedShaderOutputResources = ", o.max_shader_outputs);
        for (uint32_t k = 0; k < 2; ++k) {
            const uint32_t(&v)[3] = k ? o.max_group_size : o.max_group_count;
            s << "const highp ivec3 gl_MaxComputeWorkGroup" << (k ? "Size" : "Count") << " = ivec3(" << v[0] << ", " << v[1] << ", " << v[2] << ");\n";
        }
        line(s, "const mediump int gl_MaxComputeUniformComponents = ", stage_uniform_components(o));
        line(s, "const mediump int gl_MaxComputeTextureImageUnits = ", o.max_compute_texture_units);
    }
    if (sh.stage == Stage::kVertex) s << "highp int gl_VertexID;\nhighp int gl_InstanceID;\nhighp vec4 gl_Position;\nhighp float gl_PointSize;\n";
    else if (sh.stage == Stage::kFragment) s << "highp vec4 gl_FragCoord;\nbool gl_FrontFacing;\nmediump vec2 gl_PointCoord;\nhighp float gl_FragDepth;\n" << (sh.es3 >= 310 ? "bool gl_HelperInvocation;\n" : "");
    else prelude_compute(s);
}
}

void prelude_text(const Shader& sh, bool gpu_shader4, Str& s) {
    const Options& o = sh.opt;
    if (sh.es3) return prelude_es3(sh, s);
    const bool vs = sh.stage == Stage::kVertex, gs = sh.stage == Stage::kGeometry, tc = sh.stage == Stage::kTessCtrl, te = sh.stage == Stage::kTessEval;
    if (sh.es) {
        line(s, "const mediump int gl_MaxVertexAttribs = ", o.max_vertex_attribs);
        line(s, "const mediump int gl_MaxVertexUniformVectors = ", stage_uniform_components(o) / 4);
        line(s, "const mediump int gl_MaxVaryingVectors = ", o.max_varying_vec4s);
        line(s, "const mediump int gl_MaxVertexTextureImageUnits = ", o.max_vertex_texture_units);
        line(s, "const mediump int gl_MaxCombinedTextureImageUnits = ", o.max_combined_texture_units);
        line(s, "const mediump int gl_MaxTextureImageUnits = ", o.max_texture_image_units);
        line(s, "const mediump int gl_MaxFragmentUniformVectors = ", stage_uniform_components(o) / 4);
        line(s, "const mediump int gl_MaxDrawBuffers = ", o.max_draw_buffers);
        s << "struct gl_DepthRangeParameters { highp float near; highp float far; highp float diff; };\n"
             "uniform gl_DepthRangeParameters gl_DepthRange;\n";
        if (vs) s << "highp vec4 gl_Position;\nmediump float gl_PointSize;\n" << (o.instancing ? "highp int gl_InstanceIDEXT;\n" : "");
        else
            s << "mediump vec4 gl_FragCoord;\nbool gl_FrontFacing;\nmediump vec4 gl_FragColor;\n"
                 "mediump vec4 gl_FragData[gl_MaxDrawBuffers];\nmediump vec2 gl_PointCoord;\n";
        return;
    }
    if (sh.compat()) {
        line(s, "const int gl_MaxLights = ", o.max_lights);
        line(s, "const int gl_MaxClipPlanes = ", o.max_clip_planes);
        line(s, "const int gl_MaxTextureUnits = ", o.max_texture_units);
        line(s, "const int gl_MaxTextureCoords = ", o.max_texture_coords);
    }
    line(s, "const int gl_MaxVertexAttribs = ", o.max_vertex_attribs);
    line(s, "const int gl_MaxVertexUniformComponents = ", stage_uniform_components(o));
    line(s, "const int gl_MaxVaryingFloats = ", o.max_varying_vec4s * 4);
    line(s, "const int gl_MaxVertexTextureImageUnits = ", o.max_vertex_texture_units);
    line(s, "const int gl_MaxCombinedTextureImageUnits = ", o.max_combined_texture_units);
    line(s, "const int gl_MaxTextureImageUnits = ", o.max_texture_image_units);
    line(s, "const int gl_MaxFragmentUniformComponents = ", stage_uniform_components(o));
    line(s, "const int gl_MaxDrawBuffers = ", o.max_draw_buffers);
    const bool v13 = sh.version >= 130, compat = sh.compat();
    if (v13) {
        line(s, "const int gl_MaxVaryingComponents = ", o.max_varying_vec4s * 4);
        line(s, "const int gl_MaxClipDistances = ", o.max_clip_planes);
        s << "const int gl_MinProgramTexelOffset = " << o.min_texel_offset << ";\n"
          << "const int gl_MaxProgramTexelOffset = " << o.max_texel_offset << ";\n";
    }
    if (sh.v140() && o.max_xfb_buffers) { // GL_ARB_enhanced_layouts
        line(s, "const int gl_MaxTransformFeedbackBuffers = ", o.max_xfb_buffers);
        line(s, "const int gl_MaxTransformFeedbackInterleavedComponents = ", o.max_xfb_components);
    }
    if (v13 && o.max_viewports) line(s, "const int gl_MaxViewports = ", o.max_viewports);
    const bool cull = v13 && o.max_cull_distances;
    if (cull) {
        line(s, "const int gl_MaxCullDistances = ", o.max_cull_distances);
        line(s, "const int gl_MaxCombinedClipAndCullDistances = ", o.max_cull_distances);
    }
    if (sh.v150()) {
        line(s, "const int gl_MaxVertexOutputComponents = ", o.max_varying_vec4s * 4);
        line(s, "const int gl_MaxGeometryInputComponents = ", o.max_varying_vec4s * 4);
        line(s, "const int gl_MaxGeometryOutputComponents = ", o.max_varying_vec4s * 4);
        line(s, "const int gl_MaxFragmentInputComponents = ", o.max_varying_vec4s * 4);
        line(s, "const int gl_MaxGeometryTextureImageUnits = ", o.max_geometry_texture_units);
        line(s, "const int gl_MaxGeometryOutputVertices = ", o.max_geometry_vertices);
        line(s, "const int gl_MaxGeometryTotalOutputComponents = ", o.max_geometry_components);
        line(s, "const int gl_MaxGeometryUniformComponents = ", stage_uniform_components(o));
        line(s, "const int gl_MaxGeometryVaryingComponents = ", o.max_varying_vec4s * 4);
    }
    if (o.tessellation && sh.v150()) {
        line(s, "const int gl_MaxPatchVertices = ", o.max_patch_vertices);
        line(s, "const int gl_MaxTessGenLevel = ", o.max_tess_level);
        line(s, "const int gl_MaxTessPatchComponents = ", o.max_patch_vec4s * 4);
        line(s, "const int gl_MaxTessControlTotalOutputComponents = ", o.max_control_vec4s * 4);
        constexpr const char* kStage[2] = {"Control", "Evaluation"};
        for (uint32_t k = 0; k < 2; ++k) {
            s << "const int gl_MaxTess" << kStage[k];
            line(s, "InputComponents = ", o.max_varying_vec4s * 4);
            s << "const int gl_MaxTess" << kStage[k];
            line(s, "OutputComponents = ", o.max_varying_vec4s * 4);
            s << "const int gl_MaxTess" << kStage[k];
            line(s, "UniformComponents = ", stage_uniform_components(o));
            s << "const int gl_MaxTess" << kStage[k];
            line(s, "TextureImageUnits = ", k ? o.max_eval_texture_units : o.max_control_texture_units);
        }
    }
    // Limits of writable memory; per-stage ones are indexed by Stage
    auto stages = [&](const char* what, const uint32_t (&v)[kStages], uint32_t all) {
        constexpr const char* kStage[kStages] = {"Vertex", "Fragment", "Compute", "Geometry", "TessControl", "TessEvaluation"};
        for (uint32_t k = 0; k < kStages; ++k) {
            if (k == 2 && !o.compute) continue;
            s << "const int gl_Max" << kStage[k] << what;
            line(s, " = ", v[k]);
        }
        s << "const int gl_MaxCombined" << what;
        line(s, " = ", all);
    };
    if (o.atomic_counters && v13) {
        stages("AtomicCounters", o.max_counters, o.max_combined_counters);
        stages("AtomicCounterBuffers", o.max_counter_buffers, o.max_combined_counter_buffers);
        line(s, "const int gl_MaxAtomicCounterBindings = ", o.max_counter_bindings);
        line(s, "const int gl_MaxAtomicCounterBufferSize = ", o.max_counter_buffer_size);
    }
    if (o.images && v13) {
        stages("ImageUniforms", o.max_images, o.max_combined_images);
        line(s, "const int gl_MaxImageUnits = ", o.max_image_units);
        line(s, "const int gl_MaxCombinedImageUnitsAndFragmentOutputs = ", o.max_shader_outputs);
        line(s, "const int gl_MaxCombinedShaderOutputResources = ", o.max_shader_outputs);
        line(s, "const int gl_MaxImageSamples = ", 0);
    }
    if (o.max_es >= 310 && v13) line(s, "const int gl_MaxSamples = ", o.max_samples);
    if (o.compute && v13) {
        s << "const ivec3 gl_MaxComputeWorkGroupCount = ivec3(" << o.max_group_count[0] << ", " << o.max_group_count[1] << ", " << o.max_group_count[2]
          << ");\nconst ivec3 gl_MaxComputeWorkGroupSize = ivec3(" << o.max_group_size[0] << ", " << o.max_group_size[1] << ", " << o.max_group_size[2] << ");\n";
        line(s, "const int gl_MaxComputeUniformComponents = ", stage_uniform_components(o));
        line(s, "const int gl_MaxComputeTextureImageUnits = ", o.max_compute_texture_units);
    }
    s << "struct gl_DepthRangeParameters { float near; float far; float diff; };\nuniform gl_DepthRangeParameters gl_DepthRange;\n";
    if (sh.stage == Stage::kCompute) return prelude_compute(s);
    if (cull && !tc) s << "varying float gl_CullDistance[];\n"; // an output or an input in the other stages
    if (compat) prelude_fixed(s);
    if (gs || tc || te) {
        constexpr const char* kCompat[] = {"vec4 gl_FrontColor", "vec4 gl_BackColor", "vec4 gl_FrontSecondaryColor",
                                           "vec4 gl_BackSecondaryColor", "vec4 gl_TexCoord[]", "float gl_FogFragCoord"};
        auto block = [&](const char* dir, const char* inst) {
            s << dir << " gl_PerVertex { vec4 gl_Position; float gl_PointSize; float gl_ClipDistance[];";
            if (cull) s << " float gl_CullDistance[];";
            for (uint32_t k = 0; compat && k < 6; ++k) s << ' ' << kCompat[k] << ';';
            s << (compat ? " vec4 gl_ClipVertex; } " : " } ") << inst << ";\n";
        };
        if (sh.v150() || tc || te) block("in", "gl_in[]"); // interface blocks; GLSL 1.20 geometry shaders have gl_PositionIn
        if (tc) block("out", "gl_out[]");
        if (tc || te) {
            s << "int gl_PatchVerticesIn;\nint gl_PrimitiveID;\n" << (tc ? "int gl_InvocationID;\n" : "vec3 gl_TessCoord;\nvec4 gl_Position;\nfloat gl_PointSize;\n");
            constexpr const char* kLevels[] = {"gl_TessLevelOuter[4]", "gl_TessLevelInner[2]"};
            for (const char* v : kLevels) s << "patch " << (tc ? "out float " : "in float ") << v << ";\n";
        }
        if (tc) return;
        if (gs) s << "int gl_PrimitiveIDIn;\nint gl_PrimitiveID;\nint gl_Layer;\nvec4 gl_Position;\nfloat gl_PointSize;\n";
        if (gs && o.gpu_shader5) s << "int gl_InvocationID;\n";
        if (gs && o.max_viewports) s << "int gl_ViewportIndex;\n";
        if (v13) s << "varying float gl_ClipDistance[];\n";
        for (uint32_t k = 0; compat && k < 6; ++k) s << "varying " << kCompat[k] << ";\n";
        if (compat) s << "vec4 gl_ClipVertex;\n";
    } else if (vs) {
        if (compat) {
            s << "attribute vec4 gl_Vertex;\nattribute vec3 gl_Normal;\nattribute vec4 gl_Color;\n"
                 "attribute vec4 gl_SecondaryColor;\nattribute float gl_FogCoord;\n";
            for (uint32_t i = 0; i < 8; ++i) s << "attribute vec4 gl_MultiTexCoord" << i << ";\n";
            s << "vec4 gl_ClipVertex;\nvarying vec4 gl_FrontColor;\nvarying vec4 gl_BackColor;\nvarying vec4 gl_FrontSecondaryColor;\n"
                 "varying vec4 gl_BackSecondaryColor;\nvarying vec4 gl_TexCoord[];\nvarying float gl_FogFragCoord;\n";
        }
        s << "int gl_InstanceIDARB;\nint gl_InstanceIDEXT;\nint gl_InstanceID;\nvec4 gl_Position;\nfloat gl_PointSize;\n";
        if (o.draw_parameters && sh.v140()) s << "uniform int gl_BaseVertexARB, gl_BaseInstanceARB, gl_DrawIDARB;\n";
        if (o.draw_parameters && sh.version >= 460) s << "uniform int gl_BaseVertex, gl_BaseInstance, gl_DrawID;\n";
        if (v13 && o.vertex_layer) s << (o.max_viewports ? "int gl_Layer;\nint gl_ViewportIndex;\n" : "int gl_Layer;\n");
        if (v13 || gpu_shader4) s << "int gl_VertexID;\n";
        if (v13) s << "varying float gl_ClipDistance[];\n";
    } else {
        s << "vec4 gl_FragCoord;\nbool gl_FrontFacing;\nvec4 gl_FragColor;\nvec4 gl_FragData[gl_MaxDrawBuffers];\n"
             "float gl_FragDepth;\nvec2 gl_PointCoord;\n";
        if (compat)
            s << "varying vec4 gl_Color;\nvarying vec4 gl_SecondaryColor;\nvarying vec4 gl_TexCoord[];\nvarying float gl_FogFragCoord;\n";
        if (v13) s << "varying float gl_ClipDistance[];\n";
        if (sh.v150() || gpu_shader4) s << "int gl_PrimitiveID;\n";
        if (v13 && o.max_viewports) s << "int gl_Layer;\nint gl_ViewportIndex;\n";
        if (sh.opt.sample_shading) s << "uniform int gl_NumSamples;\nint gl_SampleID;\nvec2 gl_SamplePosition;\nint gl_SampleMask[1];\n";
        if (o.gpu_shader5) s << "int gl_SampleMaskIn[1];\n";
        if (o.max_es >= 310 && v13) s << "bool gl_HelperInvocation;\n";
    }
}

namespace {
// State of the fixed-function pipeline
void prelude_fixed(Str& s) {
    constexpr const char* kMats[] = {"ModelView", "Projection", "ModelViewProjection"};
    constexpr const char* kVariants[] = {"", "Inverse", "Transpose", "InverseTranspose"};
    for (const char* v : kVariants) {
        for (const char* m : kMats) s << "uniform mat4 gl_" << m << "Matrix" << v << ";\n";
        s << "uniform mat4 gl_TextureMatrix" << v << "[gl_MaxTextureCoords];\n";
    }
    s << "uniform mat3 gl_NormalMatrix;\nuniform float gl_NormalScale;\n"
         "uniform vec4 gl_ClipPlane[gl_MaxClipPlanes];\n"
         "struct gl_PointParameters { float size; float sizeMin; float sizeMax; float fadeThresholdSize;\n"
         "  float distanceConstantAttenuation; float distanceLinearAttenuation; float distanceQuadraticAttenuation; };\n"
         "uniform gl_PointParameters gl_Point;\n"
         "struct gl_MaterialParameters { vec4 emission; vec4 ambient; vec4 diffuse; vec4 specular; float shininess; };\n"
         "uniform gl_MaterialParameters gl_FrontMaterial;\nuniform gl_MaterialParameters gl_BackMaterial;\n"
         "struct gl_LightSourceParameters { vec4 ambient; vec4 diffuse; vec4 specular; vec4 position;\n"
         "  vec4 halfVector; vec3 spotDirection; float spotExponent; float spotCutoff; float spotCosCutoff;\n"
         "  float constantAttenuation; float linearAttenuation; float quadraticAttenuation; };\n"
         "uniform gl_LightSourceParameters gl_LightSource[gl_MaxLights];\n"
         "struct gl_LightModelParameters { vec4 ambient; };\n"
         "uniform gl_LightModelParameters gl_LightModel;\n"
         "struct gl_LightModelProducts { vec4 sceneColor; };\n"
         "uniform gl_LightModelProducts gl_FrontLightModelProduct;\n"
         "uniform gl_LightModelProducts gl_BackLightModelProduct;\n"
         "struct gl_LightProducts { vec4 ambient; vec4 diffuse; vec4 specular; };\n"
         "uniform gl_LightProducts gl_FrontLightProduct[gl_MaxLights];\n"
         "uniform gl_LightProducts gl_BackLightProduct[gl_MaxLights];\n"
         "uniform vec4 gl_TextureEnvColor[gl_MaxTextureUnits];\n";
    constexpr const char* kPlanes[] = {"Eye", "Object"};
    constexpr const char* kCoords[] = {"S", "T", "R", "Q"};
    for (const char* pl : kPlanes)
        for (const char* c : kCoords) s << "uniform vec4 gl_" << pl << "Plane" << c << "[gl_MaxTextureCoords];\n";
    s << "struct gl_FogParameters { vec4 color; float density; float start; float end; float scale; };\n"
         "uniform gl_FogParameters gl_Fog;\n";
}
} // namespace

} // namespace gpu::shader::glsl
