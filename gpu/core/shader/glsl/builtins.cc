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
    pGU, pU,         // uint genType, N = 1..4 / uint
    pVN, pIN, pUN, pBN, // vecN / ivecN / uvecN / bvecN, N = 2..4
    pM, pMT,         // matCxR / matRxC
    pMR, pMC,        // vecR / vecC (outerProduct)
    pMS,             // square matCxC
};

constexpr uint8_t fFrag = 1, fVert = 2, fDesk = 4, f120 = 8, fDeriv = 16, fArr = 32, f130 = 64,
                  fLod = 128; // GL_ARB_shader_texture_lod
constexpr uint16_t fGeom = 256, fBits = 512, // GL_ARB_shader_bit_encoding
                   fGather = 1024, fLodq = 2048, fLevels = 4096, // GL_ARB_texture_gather, _query_lod, _query_levels
                   f140 = 8192, f150 = 16384, fPack = 32768; // GL_ARB_shading_language_packing

struct Fn {
    const char* name;
    In in;
    P ret;
    uint8_t np;
    P p[3];
    uint16_t flags;
};

constexpr Fn kFns[] = {
    {"EmitVertex", In::kEmitVertex, pVoid, 0, {}, fGeom},
    {"EndPrimitive", In::kEndPrimitive, pVoid, 0, {}, fGeom},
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
    {"min", In::kMin, pGU, 2, {pGU, pGU}, f130},
    {"min", In::kMin, pGU, 2, {pGU, pU}, f130},
    {"max", In::kMax, pGU, 2, {pGU, pGU}, f130},
    {"max", In::kMax, pGU, 2, {pGU, pU}, f130},
    {"clamp", In::kClamp, pGU, 3, {pGU, pGU, pGU}, f130},
    {"clamp", In::kClamp, pGU, 3, {pGU, pU, pU}, f130},
    {"min", In::kMin, pG, 2, {pG, pG}, 0},
    {"min", In::kMin, pG, 2, {pG, pF}, 0},
    {"max", In::kMax, pG, 2, {pG, pG}, 0},
    {"max", In::kMax, pG, 2, {pG, pF}, 0},
    {"clamp", In::kClamp, pG, 3, {pG, pG, pG}, 0},
    {"clamp", In::kClamp, pG, 3, {pG, pF, pF}, 0},
    {"mix", In::kMix, pG, 3, {pG, pG, pG}, 0},
    {"mix", In::kMix, pG, 3, {pG, pG, pF}, 0},
    {"mix", In::kMixSel, pG, 3, {pG, pG, pGB}, f130},
    {"sinh", In::kSinh, pG, 1, {pG}, f130},
    {"cosh", In::kCosh, pG, 1, {pG}, f130},
    {"tanh", In::kTanh, pG, 1, {pG}, f130},
    {"asinh", In::kAsinh, pG, 1, {pG}, f130},
    {"acosh", In::kAcosh, pG, 1, {pG}, f130},
    {"atanh", In::kAtanh, pG, 1, {pG}, f130},
    {"trunc", In::kTrunc, pG, 1, {pG}, f130},
    {"round", In::kRound, pG, 1, {pG}, f130},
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
    {"packUnorm2x16", In::kPackUnorm2x16, pU, 1, {pV2}, fDesk | fPack},
    {"packSnorm2x16", In::kPackSnorm2x16, pU, 1, {pV2}, fDesk | fPack},
    {"packUnorm4x8", In::kPackUnorm4x8, pU, 1, {pV4}, fDesk | fPack},
    {"packSnorm4x8", In::kPackSnorm4x8, pU, 1, {pV4}, fDesk | fPack},
    {"unpackUnorm2x16", In::kUnpackUnorm2x16, pV2, 1, {pU}, fDesk | fPack},
    {"unpackSnorm2x16", In::kUnpackSnorm2x16, pV2, 1, {pU}, fDesk | fPack},
    {"unpackUnorm4x8", In::kUnpackUnorm4x8, pV4, 1, {pU}, fDesk | fPack},
    {"unpackSnorm4x8", In::kUnpackSnorm4x8, pV4, 1, {pU}, fDesk | fPack},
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
    {"lessThan", In::kLessThan, pBN, 2, {pUN, pUN}, f130},
    {"lessThanEqual", In::kLessThanEqual, pBN, 2, {pUN, pUN}, f130},
    {"greaterThan", In::kGreaterThan, pBN, 2, {pUN, pUN}, f130},
    {"greaterThanEqual", In::kGreaterThanEqual, pBN, 2, {pUN, pUN}, f130},
    {"equal", In::kEqual, pBN, 2, {pUN, pUN}, f130},
    {"notEqual", In::kNotEqual, pBN, 2, {pUN, pUN}, f130},
    {"dFdx", In::kDFdx, pG, 1, {pG}, fFrag | fDeriv},
    {"dFdy", In::kDFdy, pG, 1, {pG}, fFrag | fDeriv},
    {"fwidth", In::kFwidth, pG, 1, {pG}, fFrag | fDeriv},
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
    uint8_t flags;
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
                   sProjR = sProj | sRect;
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
    uint16_t flags;
};
constexpr TexelFn kTexelFns[] = {
    {"texelFetch", In::kTexelFetch, sPlain | sArr | sMs | sR | sBuf, f130},
    {"texelFetchOffset", In::kTexelFetchOffset, sPlain | sArr | sR, f130},
    {"textureSize", In::kTexSize, sPlain | sC | sCA | sCAS | sArr | s1S | s2S | sCS | s1AS | s2AS | sMs | sRect | sBuf, f130},
    {"textureQueryLevels", In::kTexLevels, sPlain | sC | sCA | sCAS | sArr | s1S | s2S | sCS | s1AS | s2AS, fDesk | fLevels},
    {"textureQueryLOD", In::kTexLodq, sPlain | sC | sCA | sCAS | sArr | s1S | s2S | sCS | s1AS | s2AS, fDesk | fFrag | fLodq},
    {"textureGather", In::kTexGather, s2 | s2A | sC | sCA, fDesk | fGather},
    {"textureGatherOffset", In::kTexGatherOffset, s2 | s2A, fDesk | fGather},
};

bool uses_n(P p) { return p == pG || p == pGO || p == pGB || p == pGI || p == pGU || p == pVN || p == pIN || p == pUN || p == pBN; }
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
    case pIN: case pGI: return mk(Base::kInt, n);
    case pI: return mk(Base::kInt);
    case pUN: case pGU: return mk(Base::kUint, n);
    case pU: return mk(Base::kUint);
    case pBN: case pGB: return mk(Base::kBool, n);
    case pM: return mk(Base::kFloat, r, c);
    case pMT: return mk(Base::kFloat, c, r);
    case pMR: return mk(Base::kFloat, r);
    case pMC: return mk(Base::kFloat, c);
    case pMS: return c == r ? mk(Base::kFloat, r, c) : mk(Base::kVoid);
    }
    return mk(Base::kVoid);
}

const char* unavailable(const Shader& sh, uint16_t flags, const uint32_t* exts) {
    const bool v13 = !sh.es && sh.version >= 130;
    if ((flags & fGeom) && sh.stage != Stage::kGeometry) return "is only available in geometry shaders";
    if ((flags & fDesk) && sh.es) return "is not available in GLSL ES";
    if ((flags & f130) && !v13) return "requires GLSL 1.30";
    if ((flags & fArr) && !v13 && !exts[kExtTexArray]) return "requires '#extension GL_EXT_texture_array'";
    if ((flags & f120) && (sh.es || sh.version < 120)) return "requires GLSL 1.20";
    if ((flags & f140) && (sh.es || sh.version < 140)) return "requires GLSL 1.40";
    if ((flags & f150) && (sh.es || sh.version < 150)) return "requires GLSL 1.50";
    if ((flags & fFrag) && sh.stage != Stage::kFragment) return "is only available in fragment shaders";
    if ((flags & fLod) && !exts[kExtTexLod]) return "requires '#extension GL_ARB_shader_texture_lod'";
    if ((flags & fBits) && !exts[kExtBitEnc]) return "requires '#extension GL_ARB_shader_bit_encoding'";
    if ((flags & fPack) && !exts[kExtPacking]) return "requires '#extension GL_ARB_shading_language_packing'";
    if ((flags & fGather) && !exts[kExtTexGather]) return "requires '#extension GL_ARB_texture_gather'";
    if ((flags & fLodq) && !exts[kExtTexLodq]) return "requires '#extension GL_ARB_texture_query_lod'";
    if ((flags & fLevels) && !exts[kExtTexLevels]) return "requires '#extension GL_ARB_texture_query_levels'";
    if ((flags & fVert) && sh.stage != Stage::kVertex && !v13 && !exts[kExtTexLod]) return "is only available in vertex shaders";
    if ((flags & fDeriv) && sh.es && !exts[kExtDerivatives]) return "requires GL_OES_standard_derivatives";
    return nullptr;
}

bool conv_ok(const Type& from, const Type& to) {
    return from.integer() && to.base == Base::kFloat && !from.arr() && from.cols == 1 && to.cols == 1 &&
           from.rows == to.rows;
}

// Matches the arguments against n parameters: 0 no match, 1 match with the needed conversions in mask
bool match_args(const Type* params, const Type* args, uint32_t n, bool conv, uint8_t& mask) {
    mask = 0;
    for (uint32_t i = 0; i < n; ++i) {
        if (params[i] == args[i]) continue;
        if (!conv || !conv_ok(args[i], params[i])) return false;
        mask |= static_cast<uint8_t>(1u << i);
    }
    return true;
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
    const uint16_t skip = samp && (sk == Samp::kCubeArray || ref_arg) ? f130 : 0;
    auto finish = [&](In in, const Type& ret, uint32_t np) {
        for (int pass = 0; pass < (allow_conv ? 2 : 1); ++pass)
            if (np == n && match_args(out.params, args, n, pass, out.conv_mask)) {
                out.in = in, out.ret = ret, out.n = n;
                return true;
            }
        return false;
    };
    for (const TexelFn& f : kTexelFns) {
        if (!str_eq(f.name, name)) continue;
        named = true;
        const bool ms = samp && (sMs & sb(sk)); // these types come with their extension
        if (const char* u = unavailable(sh, ms ? fDesk : static_cast<uint16_t>(f.flags & ~skip), exts)) {
            *msg = u;
            return -3;
        }
        if (!samp || !(f.samps & sb(sk))) continue;
        const uint8_t nc = static_cast<uint8_t>((cube ? 2 : ss.dims) + ss.array);
        uint32_t np = 0;
        out.params[np++] = args[0];
        if (f.in >= In::kTexLevels) {
            const bool lodq = f.in == In::kTexLodq;
            if (f.in != In::kTexLevels) out.params[np++] = mk(Base::kFloat, static_cast<uint8_t>(ss.dims + (ss.array && !lodq)));
            if (f.in == In::kTexGatherOffset) out.params[np++] = mk(Base::kInt, ss.dims);
            const Type ret = f.in == In::kTexLevels ? mk(Base::kInt) : lodq ? mk(Base::kFloat, 2) : mk(args[0].ret, 4);
            if (finish(f.in, ret, np)) return 1;
            continue;
        }
        if (f.in != In::kTexSize) out.params[np++] = mk(Base::kInt, nc);
        const bool levels = !ms && !((sRect | sBuf) & sb(sk));
        if (levels || (ms && f.in != In::kTexSize)) out.params[np++] = mk(Base::kInt); // level of detail or sample
        if (f.in == In::kTexelFetchOffset) out.params[np++] = mk(Base::kInt, ss.dims);
        if (finish(f.in, f.in == In::kTexSize ? mk(Base::kInt, nc) : mk(args[0].ret, 4), np)) return 1;
    }
    for (const TexFn& f : kTexFns) {
        if (!str_eq(f.name, name)) continue;
        named = true;
        if (const char* u = unavailable(sh, static_cast<uint16_t>(f.flags & ~skip), exts)) {
            *msg = u;
            return -3;
        }
        if (!samp || !(f.samps & sb(sk)) || (f.old && args[0].ret != Base::kFloat)) continue;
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
    uint8_t stage; // 1 VS, 2 FS, 4 GS
    uint8_t loc;
    bool ro;
};
constexpr BiVar kBiVars[] = {
    {"gl_Position", Bi::kPosition, 5, 0, false},
    {"gl_PointSize", Bi::kPointSize, 5, 0, false},
    {"gl_ClipVertex", Bi::kClipVertex, 5, 0, false},
    {"gl_FrontColor", Bi::kFrontColor, 5, 0, false},
    {"gl_BackColor", Bi::kBackColor, 5, 0, false},
    {"gl_FrontSecondaryColor", Bi::kFrontSecondaryColor, 5, 0, false},
    {"gl_BackSecondaryColor", Bi::kBackSecondaryColor, 5, 0, false},
    {"gl_TexCoord", Bi::kTexCoord, 7, 0, false},
    {"gl_FogFragCoord", Bi::kFogFragCoord, 7, 0, false},
    {"gl_Vertex", Bi::kAttrib, 1, 0, true},
    {"gl_Normal", Bi::kAttrib, 1, 2, true},
    {"gl_Color", Bi::kAttrib, 1, 3, true},
    {"gl_SecondaryColor", Bi::kAttrib, 1, 4, true},
    {"gl_FogCoord", Bi::kAttrib, 1, 5, true},
    {"gl_MultiTexCoord0", Bi::kAttrib, 1, 8, true},
    {"gl_MultiTexCoord1", Bi::kAttrib, 1, 9, true},
    {"gl_MultiTexCoord2", Bi::kAttrib, 1, 10, true},
    {"gl_MultiTexCoord3", Bi::kAttrib, 1, 11, true},
    {"gl_MultiTexCoord4", Bi::kAttrib, 1, 12, true},
    {"gl_MultiTexCoord5", Bi::kAttrib, 1, 13, true},
    {"gl_MultiTexCoord6", Bi::kAttrib, 1, 14, true},
    {"gl_MultiTexCoord7", Bi::kAttrib, 1, 15, true},
    {"gl_InstanceIDARB", Bi::kInstanceId, 1, 0, true},
    {"gl_InstanceID", Bi::kInstanceId, 1, 0, true}, // ARB_draw_instanced allows both names
    {"gl_VertexID", Bi::kVertexId, 1, 0, true},
    {"gl_BaseVertexARB", Bi::kDrawParam, 1, 0, true},
    {"gl_BaseInstanceARB", Bi::kDrawParam, 1, 0, true},
    {"gl_DrawIDARB", Bi::kDrawParam, 1, 0, true},
    {"gl_ClipDistance", Bi::kClipDistance, 5, 0, false},
    {"gl_ClipDistance", Bi::kClipDistance, 2, 0, true},
    {"gl_CullDistance", Bi::kCullDistance, 5, 0, false},
    {"gl_CullDistance", Bi::kCullDistance, 2, 0, true},
    {"gl_PrimitiveIDIn", Bi::kPrimitiveIdIn, 4, 0, true},
    {"gl_PrimitiveID", Bi::kPrimitiveId, 4, 0, false},
    {"gl_PrimitiveID", Bi::kPrimitiveId, 2, 0, true},
    {"gl_Layer", Bi::kLayer, 5, 0, false},
    {"gl_Layer", Bi::kLayer, 2, 0, true},
    {"gl_ViewportIndex", Bi::kViewport, 5, 0, false},
    {"gl_ViewportIndex", Bi::kViewport, 2, 0, true},
    {"gl_PerVertex.gl_Position", Bi::kPosition, 4, 0, true},
    {"gl_PerVertex.gl_PointSize", Bi::kPointSize, 4, 0, true},
    {"gl_PerVertex.gl_ClipDistance", Bi::kClipDistance, 4, 0, true},
    {"gl_PerVertex.gl_CullDistance", Bi::kCullDistance, 4, 0, true},
    {"gl_PerVertex.gl_ClipVertex", Bi::kClipVertex, 4, 0, true},
    {"gl_PerVertex.gl_FrontColor", Bi::kFrontColor, 4, 0, true},
    {"gl_PerVertex.gl_BackColor", Bi::kBackColor, 4, 0, true},
    {"gl_PerVertex.gl_FrontSecondaryColor", Bi::kFrontSecondaryColor, 4, 0, true},
    {"gl_PerVertex.gl_BackSecondaryColor", Bi::kBackSecondaryColor, 4, 0, true},
    {"gl_PerVertex.gl_TexCoord", Bi::kTexCoord, 4, 0, true},
    {"gl_PerVertex.gl_FogFragCoord", Bi::kFogFragCoord, 4, 0, true},
    {"gl_FragCoord", Bi::kFragCoord, 2, 0, true},
    {"gl_FrontFacing", Bi::kFrontFacing, 2, 0, true},
    {"gl_PointCoord", Bi::kPointCoord, 2, 0, true},
    {"gl_FragColor", Bi::kFragColor, 2, 0, false},
    {"gl_FragData", Bi::kFragData, 2, 0, false},
    {"gl_FragDepth", Bi::kFragDepth, 2, 0, false},
    {"gl_SampleID", Bi::kSampleId, 2, 0, true},
    {"gl_SamplePosition", Bi::kSamplePos, 2, 0, true},
    {"gl_SampleMask", Bi::kSampleMask, 2, 0, false},
    {"gl_Color", Bi::kColor, 2, 0, true},
    {"gl_SecondaryColor", Bi::kSecondaryColor, 2, 0, true},
};

void line(Str& s, const char* a, uint32_t v) { s << a << v << ";\n"; }

} // namespace

int resolve_builtin(const Shader& sh, const char* name, const Type* args, uint32_t n, bool allow_conv,
                    const uint32_t* exts, BuiltinMatch& out, const char** msg) {
    if (const int r = resolve_texture(sh, name, args, n, allow_conv, exts, out, msg)) return r;
    bool named = false;
    const char* why = nullptr;
    for (int pass = 0; pass < 2; ++pass) {
        if (pass && !allow_conv) break;
        int matches = 0;
        for (const Fn& f : kFns) {
            if (!str_eq(f.name, name)) continue;
            named = true;
            if (f.np != n) continue;
            // genType patterns include the scalar (N = 1), vecN patterns start at 2
            auto gen = [](P p) { return p == pG || p == pGI || p == pGU; };
            bool gn = uses_n(f.ret), gm = uses_m(f.ret), g1 = gen(f.ret);
            for (uint8_t i = 0; i < f.np; ++i) gn |= uses_n(f.p[i]), gm |= uses_m(f.p[i]), g1 |= gen(f.p[i]);
            for (uint8_t nn = gn ? (g1 ? 1 : 2) : 1; nn <= (gn ? 4 : 1); ++nn)
                for (uint8_t c = gm ? 2 : 1; c <= (gm ? 4 : 1); ++c)
                    for (uint8_t r = gm ? 2 : 1; r <= (gm ? 4 : 1); ++r) {
                        uint8_t mask = 0;
                        bool ok = true;
                        for (uint8_t i = 0; i < f.np && ok; ++i) {
                            const Type pt = concrete(f.p[i], nn, c, r);
                            if (pt == args[i]) continue;
                            if (pass && f.p[i] != pGO && conv_ok(args[i], pt)) mask |= static_cast<uint8_t>(1u << i);
                            else ok = false;
                        }
                        if (!ok) continue;
                        const bool fixed = f.in == In::kFtransform && !sh.es && !sh.compat();
                        const bool vonly = f.in == In::kFtransform && sh.stage != Stage::kVertex;
                        if (const char* u = vonly ? "is only available in vertex shaders" : fixed ? "requires a compatibility context in GLSL 1.40" : unavailable(sh, f.flags, exts)) {
                            why = u;
                            continue;
                        }
                        if (matches) {
                            // The same concrete signature from another pattern (e.g. mod(g, f) with N = 1)
                            bool same = out.in == f.in;
                            for (uint8_t i = 0; i < f.np && same; ++i) same = out.params[i] == concrete(f.p[i], nn, c, r);
                            if (!same) ++matches;
                            continue;
                        }
                        ++matches;
                        out.in = f.in, out.ret = concrete(f.ret, nn, c, r), out.n = f.np, out.conv_mask = mask;
                        for (uint8_t i = 0; i < f.np; ++i) out.params[i] = concrete(f.p[i], nn, c, r);
                    }
        }
        if (matches == 1) return 1;
        if (matches > 1) return -2;
    }
    if (why) {
        *msg = why;
        return -3;
    }
    return named ? -1 : 0;
}

bool is_builtin_fn(const char* name) {
    for (const Fn& f : kFns)
        if (str_eq(f.name, name)) return true;
    for (const TexFn& f : kTexFns)
        if (str_eq(f.name, name)) return true;
    for (const TexelFn& f : kTexelFns)
        if (str_eq(f.name, name)) return true;
    return false;
}

bool intrin_const_foldable(In in) {
    if (is_texture(in)) return false;
    switch (in) {
    case In::kFtransform: case In::kModf: case In::kEmitVertex: case In::kEndPrimitive:
    case In::kNoise1: case In::kNoise2: case In::kNoise3: case In::kNoise4:
        return false;
    default: return true;
    }
}

Bi builtin_var(const Shader& sh, const char* name, uint32_t& loc, bool& readonly) {
    const uint8_t st = sh.stage == Stage::kVertex ? 1 : sh.stage == Stage::kFragment ? 2 : 4;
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
}

void prelude_text(const Shader& sh, Str& s) {
    const Options& o = sh.opt;
    const bool vs = sh.stage == Stage::kVertex, gs = sh.stage == Stage::kGeometry;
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
        if (vs) s << "highp vec4 gl_Position;\nmediump float gl_PointSize;\n";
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
    s << "struct gl_DepthRangeParameters { float near; float far; float diff; };\nuniform gl_DepthRangeParameters gl_DepthRange;\n";
    if (cull) s << "varying float gl_CullDistance[];\n"; // an output or an input in every stage
    if (compat) prelude_fixed(s);
    if (gs) {
        constexpr const char* kCompat[] = {"vec4 gl_FrontColor", "vec4 gl_BackColor", "vec4 gl_FrontSecondaryColor",
                                           "vec4 gl_BackSecondaryColor", "vec4 gl_TexCoord[]", "float gl_FogFragCoord"};
        if (sh.v150()) { // interface blocks
            s << "in gl_PerVertex { vec4 gl_Position; float gl_PointSize; float gl_ClipDistance[];";
            if (cull) s << " float gl_CullDistance[];";
            for (uint32_t k = 0; compat && k < 6; ++k) s << ' ' << kCompat[k] << ';';
            s << (compat ? " vec4 gl_ClipVertex; } gl_in[];\n" : " } gl_in[];\n");
        }
        s << "int gl_PrimitiveIDIn;\nint gl_PrimitiveID;\nint gl_Layer;\nvec4 gl_Position;\nfloat gl_PointSize;\n";
        if (o.max_viewports) s << "int gl_ViewportIndex;\n";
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
        s << "int gl_InstanceIDARB;\nint gl_InstanceID;\nvec4 gl_Position;\nfloat gl_PointSize;\n";
        if (o.draw_parameters && sh.v140()) s << "uniform int gl_BaseVertexARB, gl_BaseInstanceARB, gl_DrawIDARB;\n";
        if (v13 && o.vertex_layer) s << (o.max_viewports ? "int gl_Layer;\nint gl_ViewportIndex;\n" : "int gl_Layer;\n");
        if (v13) s << "int gl_VertexID;\nvarying float gl_ClipDistance[];\n";
    } else {
        s << "vec4 gl_FragCoord;\nbool gl_FrontFacing;\nvec4 gl_FragColor;\nvec4 gl_FragData[gl_MaxDrawBuffers];\n"
             "float gl_FragDepth;\nvec2 gl_PointCoord;\n";
        if (compat)
            s << "varying vec4 gl_Color;\nvarying vec4 gl_SecondaryColor;\nvarying vec4 gl_TexCoord[];\nvarying float gl_FogFragCoord;\n";
        if (v13) s << "varying float gl_ClipDistance[];\n";
        if (sh.v150()) s << "int gl_PrimitiveID;\n";
        if (v13 && o.max_viewports) s << "int gl_Layer;\nint gl_ViewportIndex;\n";
        if (sh.opt.sample_shading) s << "uniform int gl_NumSamples;\nint gl_SampleID;\nvec2 gl_SamplePosition;\nint gl_SampleMask[1];\n";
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
