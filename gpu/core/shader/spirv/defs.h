// SPIR-V and GLSL.std.450 enumerants used by the shader IR frontend
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

namespace gpu::shader::spv {

constexpr uint32_t kMagic = 0x07230203u;

enum SpvOp : uint16_t {
    OpNop = 0, OpUndef = 1, OpSourceContinued = 2, OpSource = 3, OpSourceExtension = 4, OpName = 5, OpMemberName = 6,
    OpString = 7, OpLine = 8, OpExtension = 10, OpExtInstImport = 11, OpExtInst = 12, OpMemoryModel = 14,
    OpEntryPoint = 15, OpExecutionMode = 16, OpCapability = 17, OpTypeVoid = 19, OpTypeBool = 20, OpTypeInt = 21,
    OpTypeFloat = 22, OpTypeVector = 23, OpTypeMatrix = 24, OpTypeImage = 25, OpTypeSampler = 26,
    OpTypeSampledImage = 27, OpTypeArray = 28, OpTypeRuntimeArray = 29, OpTypeStruct = 30, OpTypePointer = 32,
    OpTypeFunction = 33, OpTypeForwardPointer = 39, OpConstantTrue = 41, OpConstantFalse = 42, OpConstant = 43,
    OpConstantComposite = 44, OpConstantNull = 46, OpSpecConstantTrue = 48, OpSpecConstantFalse = 49,
    OpSpecConstant = 50, OpSpecConstantComposite = 51, OpSpecConstantOp = 52, OpFunction = 54,
    OpFunctionParameter = 55, OpFunctionEnd = 56, OpFunctionCall = 57, OpVariable = 59, OpLoad = 61, OpStore = 62,
    OpImageTexelPointer = 60, OpCopyMemory = 63, OpAccessChain = 65, OpInBoundsAccessChain = 66, OpArrayLength = 68,
    OpDecorate = 71, OpMemberDecorate = 72,
    OpDecorationGroup = 73, OpGroupDecorate = 74, OpGroupMemberDecorate = 75, OpVectorExtractDynamic = 77,
    OpVectorInsertDynamic = 78, OpVectorShuffle = 79, OpCompositeConstruct = 80, OpCompositeExtract = 81,
    OpCompositeInsert = 82, OpCopyObject = 83, OpTranspose = 84, OpSampledImage = 86,
    OpImageSampleImplicitLod = 87, OpImageSampleExplicitLod = 88, OpImageSampleDrefImplicitLod = 89,
    OpImageSampleDrefExplicitLod = 90, OpImageSampleProjImplicitLod = 91, OpImageSampleProjExplicitLod = 92,
    OpImageSampleProjDrefImplicitLod = 93, OpImageSampleProjDrefExplicitLod = 94, OpImageFetch = 95, OpImageGather = 96, OpImageDrefGather = 97,
    OpImageRead = 98, OpImageWrite = 99, OpImage = 100,
    OpImageQuerySizeLod = 103, OpImageQuerySize = 104, OpImageQueryLod = 105, OpImageQueryLevels = 106, OpImageQuerySamples = 107, OpConvertFToU = 109,
    OpConvertFToS = 110, OpConvertSToF = 111, OpConvertUToF = 112, OpUConvert = 113, OpSConvert = 114,
    OpFConvert = 115, OpQuantizeToF16 = 116, OpBitcast = 124, OpSNegate = 126, OpFNegate = 127, OpIAdd = 128,
    OpFAdd = 129, OpISub = 130, OpFSub = 131, OpIMul = 132, OpFMul = 133, OpUDiv = 134, OpSDiv = 135, OpFDiv = 136,
    OpUMod = 137, OpSRem = 138, OpSMod = 139, OpFRem = 140, OpFMod = 141, OpVectorTimesScalar = 142,
    OpMatrixTimesScalar = 143, OpVectorTimesMatrix = 144, OpMatrixTimesVector = 145, OpMatrixTimesMatrix = 146,
    OpOuterProduct = 147, OpDot = 148, OpIAddCarry = 149, OpISubBorrow = 150,
    OpUMulExtended = 151, OpSMulExtended = 152, OpAny = 154, OpAll = 155, OpIsNan = 156, OpIsInf = 157,
    OpLogicalEqual = 164, OpLogicalNotEqual = 165, OpLogicalOr = 166, OpLogicalAnd = 167, OpLogicalNot = 168,
    OpSelect = 169, OpIEqual = 170, OpINotEqual = 171, OpUGreaterThan = 172, OpSGreaterThan = 173,
    OpUGreaterThanEqual = 174, OpSGreaterThanEqual = 175, OpULessThan = 176, OpSLessThan = 177,
    OpULessThanEqual = 178, OpSLessThanEqual = 179, OpFOrdEqual = 180, OpFUnordEqual = 181, OpFOrdNotEqual = 182,
    OpFUnordNotEqual = 183, OpFOrdLessThan = 184, OpFUnordLessThan = 185, OpFOrdGreaterThan = 186,
    OpFUnordGreaterThan = 187, OpFOrdLessThanEqual = 188, OpFUnordLessThanEqual = 189,
    OpFOrdGreaterThanEqual = 190, OpFUnordGreaterThanEqual = 191, OpShiftRightLogical = 194,
    OpShiftRightArithmetic = 195, OpShiftLeftLogical = 196, OpBitwiseOr = 197, OpBitwiseXor = 198,
    OpBitwiseAnd = 199, OpNot = 200, OpBitFieldInsert = 201, OpBitFieldSExtract = 202, OpBitFieldUExtract = 203,
    OpBitReverse = 204, OpBitCount = 205, OpDPdx = 207, OpDPdy = 208, OpFwidth = 209, OpDPdxFine = 210,
    OpDPdyFine = 211, OpFwidthFine = 212, OpDPdxCoarse = 213, OpDPdyCoarse = 214, OpFwidthCoarse = 215,
    OpEmitVertex = 218, OpEndPrimitive = 219, OpControlBarrier = 224, OpMemoryBarrier = 225, OpAtomicLoad = 227, OpAtomicStore = 228, OpAtomicExchange = 229,
    OpAtomicCompareExchange = 230, OpAtomicCompareExchangeWeak = 231, OpAtomicIIncrement = 232,
    OpAtomicIDecrement = 233, OpAtomicIAdd = 234, OpAtomicISub = 235, OpAtomicSMin = 236, OpAtomicUMin = 237,
    OpAtomicSMax = 238, OpAtomicUMax = 239, OpAtomicAnd = 240, OpAtomicOr = 241, OpAtomicXor = 242,
    OpPhi = 245, OpLoopMerge = 246, OpSelectionMerge = 247, OpLabel = 248, OpBranch = 249,
    OpBranchConditional = 250, OpSwitch = 251, OpKill = 252, OpReturn = 253, OpReturnValue = 254,
    OpUnreachable = 255, OpNoLine = 317, OpAtomicFlagTestAndSet = 318, OpAtomicFlagClear = 319,
    OpModuleProcessed = 330, OpExecutionModeId = 331, OpDecorateId = 332,
    OpCopyLogical = 400, OpTerminateInvocation = 4416, OpDecorateString = 5632, OpMemberDecorateString = 5633,
};

enum Capability : uint32_t {
    CapMatrix = 0, CapShader = 1, CapGeometry = 2, CapTessellation = 3, CapTessellationPointSize = 23, CapGeometryPointSize = 24, CapClipDistance = 32, CapCullDistance = 33, CapImageCubeArray = 34,
    CapUniformBufferArrayDynamicIndexing = 28, CapSampledImageArrayDynamicIndexing = 29, CapSampled1D = 43,
    CapInputAttachment = 40, CapImage1D = 44, CapSampledCubeArray = 45, CapSampledBuffer = 46, CapImageBuffer = 47,
    CapStorageImageExtendedFormats = 49, CapImageQuery = 50,
    CapDerivativeControl = 51, CapStorageImageReadWithoutFormat = 55, CapStorageImageWriteWithoutFormat = 56,
    CapSampleRateShading = 35, CapInterpolationFunction = 52, CapMultiViewport = 57, CapShaderViewportIndexLayerEXT = 5254,
};

enum Decoration : uint32_t {
    DecSpecId = 1, DecBlock = 2, DecBufferBlock = 3, DecRowMajor = 4, DecColMajor = 5, DecArrayStride = 6,
    DecMatrixStride = 7, DecBuiltIn = 11, DecNoPerspective = 13, DecFlat = 14, DecPatch = 15, DecCentroid = 16,
    DecSample = 17, DecInvariant = 18, DecStream = 29, DecLocation = 30, DecComponent = 31, DecIndex = 32,
    DecBinding = 33, DecDescriptorSet = 34, DecOffset = 35, DecXfbBuffer = 36, DecXfbStride = 37,
    DecLinkageAttributes = 41, DecInputAttachmentIndex = 43,
};

enum BuiltIn : uint32_t {
    BiPosition = 0, BiPointSize = 1, BiClipDistance = 3, BiCullDistance = 4, BiVertexId = 5, BiInstanceId = 6,
    BiPrimitiveId = 7, BiInvocationId = 8, BiLayer = 9, BiViewportIndex = 10, BiTessLevelOuter = 11,
    BiTessLevelInner = 12, BiTessCoord = 13, BiPatchVertices = 14,
    BiFragCoord = 15, BiPointCoord = 16, BiFrontFacing = 17, BiSampleId = 18, BiSamplePosition = 19, BiSampleMask = 20,
    BiFragDepth = 22, BiHelperInvocation = 23, BiVertexIndex = 42,
    BiInstanceIndex = 43, BiNumWorkgroups = 24, BiWorkgroupSize = 25, BiWorkgroupId = 26, BiLocalInvocationId = 27,
    BiGlobalInvocationId = 28, BiLocalInvocationIndex = 29,
};

enum ExecMode : uint32_t {
    ModeSpacingEqual = 1, ModeSpacingFractionalEven = 2, ModeSpacingFractionalOdd = 3, ModeVertexOrderCw = 4,
    ModeVertexOrderCcw = 5, ModePointMode = 10, ModeQuads = 24, ModeIsolines = 25,
    ModeInvocations = 0, ModeInputPoints = 19, ModeInputLines = 20, ModeInputLinesAdjacency = 21, ModeTriangles = 22,
    ModeInputTrianglesAdjacency = 23, ModeOutputVertices = 26, ModeOutputPoints = 27, ModeOutputLineStrip = 28,
    ModeOutputTriangleStrip = 29, ModePixelCenterInteger = 6, ModeOriginUpperLeft = 7, ModeOriginLowerLeft = 8, ModeEarlyFragmentTests = 9,
    ModeDepthReplacing = 12, ModeDepthGreater = 14, ModeDepthLess = 15, ModeDepthUnchanged = 16,
    ModeLocalSize = 17, ModeLocalSizeId = 38,
};

enum ExecScope : uint32_t { ScopeCrossDevice = 0, ScopeDevice = 1, ScopeWorkgroup = 2, ScopeSubgroup = 3, ScopeInvocation = 4 };

enum Dim : uint8_t { Dim1D = 0, Dim2D = 1, Dim3D = 2, DimCube = 3, DimRect = 4, DimBuffer = 5, DimSubpassData = 6 };

enum StorageClass : uint32_t {
    ScUniformConstant = 0, ScInput = 1, ScUniform = 2, ScOutput = 3, ScWorkgroup = 4, ScPrivate = 6,
    ScFunction = 7, ScPushConstant = 9, ScStorageBuffer = 12,
};

enum ImageOperand : uint32_t {
    ImBias = 0x1, ImLod = 0x2, ImGrad = 0x4, ImConstOffset = 0x8, ImOffset = 0x10, ImConstOffsets = 0x20,
    ImSample = 0x40, ImMinLod = 0x80,
};

enum Glsl : uint32_t {
    GRound = 1, GRoundEven, GTrunc, GFAbs, GSAbs, GFSign, GSSign, GFloor, GCeil, GFract, GRadians, GDegrees, GSin,
    GCos, GTan, GAsin, GAcos, GAtan, GSinh, GCosh, GTanh, GAsinh, GAcosh, GAtanh, GAtan2, GPow, GExp, GLog, GExp2,
    GLog2, GSqrt, GInverseSqrt, GDeterminant, GMatrixInverse, GModf, GModfStruct, GFMin, GUMin, GSMin, GFMax, GUMax,
    GSMax, GFClamp, GUClamp, GSClamp, GFMix, GIMix, GStep, GSmoothStep, GFma, GFrexp, GFrexpStruct, GLdexp,
    GPackSnorm4x8, GPackUnorm4x8, GPackSnorm2x16, GPackUnorm2x16, GPackHalf2x16, GPackDouble2x32,
    GUnpackSnorm2x16, GUnpackUnorm2x16, GUnpackHalf2x16, GUnpackSnorm4x8, GUnpackUnorm4x8, GUnpackDouble2x32,
    GLength, GDistance, GCross, GNormalize, GFaceForward, GReflect, GRefract, GFindILsb, GFindSMsb, GFindUMsb,
    GInterpolateAtCentroid, GInterpolateAtSample, GInterpolateAtOffset, GNMin, GNMax, GNClamp,
};

} // namespace gpu::shader::spv
