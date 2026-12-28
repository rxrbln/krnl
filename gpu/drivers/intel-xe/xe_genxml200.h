// Intel Xe2 (Battlemage) command and state packers (generated from Mesa genxml)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Source: Mesa src/intel/genxml (git 836d3e166a4ca671463fb12fd4d1370e68032863), xe2.xml (XE2, gen 20) with imports:
//   xe2.xml
//   gen125.xml
//   gen120.xml
//   gen110.xml
//   gen90.xml
//   gen80.xml
//   gen75.xml
//   gen70.xml
//   gen60.xml
//   gen45.xml
//   gen40.xml
// Regenerate with gpu/drivers/intel-xe/gen/genxml.cc; do not edit.
//
// Copyright (C) 2016 Intel Corporation
//
// Permission is hereby granted, free of charge, to any person obtaining a
// copy of this software and associated documentation files (the "Software"),
// to deal in the Software without restriction, including without limitation
// the rights to use, copy, modify, merge, publish, distribute, sublicense,
// and/or sell copies of the Software, and to permit persons to whom the
// Software is furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice (including the next
// paragraph) shall be included in all copies or substantial portions of the
// Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT.  IN NO EVENT SHALL
// THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
// FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS
// IN THE SOFTWARE.

#pragma once

#include <stdint.h>

namespace fb::xe::gx200 {

namespace detail {

constexpr uint64_t m(uint32_t w) { return w >= 64 ? ~uint64_t(0) : (uint64_t(1) << w) - 1; }
constexpr uint64_t u(uint64_t v, uint32_t s, uint32_t e) { return (v & m(e - s + 1)) << s; }
constexpr uint64_t i(int64_t v, uint32_t s, uint32_t e) { return (uint64_t(v) & m(e - s + 1)) << s; }
// address/offset: already positioned, only the field bits are kept
constexpr uint64_t a(uint64_t v, uint32_t s, uint32_t e) { return v & (m(e - s + 1) << s); }
inline uint64_t f(float v, uint32_t s) {
    uint32_t b;
    __builtin_memcpy(&b, &v, sizeof(b));
    return uint64_t(b) << s;
}
// v * 2^frac rounded to nearest, half away from zero (llroundf)
constexpr uint64_t uf(float v, uint32_t s, uint32_t e, uint32_t frac) {
    const float x = v * float(1u << frac);
    if (!(x > 0.0f)) return 0;
    uint32_t r = uint32_t(x);
    if (x - float(r) >= 0.5f) ++r;
    return u(r, s, e);
}
constexpr uint64_t sf(float v, uint32_t s, uint32_t e, uint32_t frac) {
    const float x = v * float(1u << frac);
    int32_t r = int32_t(x);
    const float d = x - float(r);
    if (d >= 0.5f) ++r;
    else if (d <= -0.5f) --r;
    return i(r, s, e);
}
// single dword struct packed into a sub-dword field
template <class S> inline uint64_t st(const S& v, uint32_t s, uint32_t e) {
    uint32_t t[1];
    v.pack(t);
    return u(t[0], s, e);
}
inline void put2(uint32_t* dw, uint64_t v) {
    dw[0] |= uint32_t(v);
    dw[1] |= uint32_t(v >> 32);
}

} // namespace detail

// enum 3D_Color_Buffer_Blend_Factor
inline constexpr uint32_t BLENDFACTOR_ONE = 1;
inline constexpr uint32_t BLENDFACTOR_SRC_COLOR = 2;
inline constexpr uint32_t BLENDFACTOR_SRC_ALPHA = 3;
inline constexpr uint32_t BLENDFACTOR_DST_ALPHA = 4;
inline constexpr uint32_t BLENDFACTOR_DST_COLOR = 5;
inline constexpr uint32_t BLENDFACTOR_SRC_ALPHA_SATURATE = 6;
inline constexpr uint32_t BLENDFACTOR_CONST_COLOR = 7;
inline constexpr uint32_t BLENDFACTOR_CONST_ALPHA = 8;
inline constexpr uint32_t BLENDFACTOR_SRC1_COLOR = 9;
inline constexpr uint32_t BLENDFACTOR_SRC1_ALPHA = 10;
inline constexpr uint32_t BLENDFACTOR_ZERO = 17;
inline constexpr uint32_t BLENDFACTOR_INV_SRC_COLOR = 18;
inline constexpr uint32_t BLENDFACTOR_INV_SRC_ALPHA = 19;
inline constexpr uint32_t BLENDFACTOR_INV_DST_ALPHA = 20;
inline constexpr uint32_t BLENDFACTOR_INV_DST_COLOR = 21;
inline constexpr uint32_t BLENDFACTOR_INV_CONST_COLOR = 23;
inline constexpr uint32_t BLENDFACTOR_INV_CONST_ALPHA = 24;
inline constexpr uint32_t BLENDFACTOR_INV_SRC1_COLOR = 25;
inline constexpr uint32_t BLENDFACTOR_INV_SRC1_ALPHA = 26;

// enum 3D_Color_Buffer_Blend_Function
inline constexpr uint32_t BLENDFUNCTION_ADD = 0;
inline constexpr uint32_t BLENDFUNCTION_SUBTRACT = 1;
inline constexpr uint32_t BLENDFUNCTION_REVERSE_SUBTRACT = 2;
inline constexpr uint32_t BLENDFUNCTION_MIN = 3;
inline constexpr uint32_t BLENDFUNCTION_MAX = 4;

// enum 3D_Compare_Function
inline constexpr uint32_t COMPAREFUNCTION_ALWAYS = 0;
inline constexpr uint32_t COMPAREFUNCTION_NEVER = 1;
inline constexpr uint32_t COMPAREFUNCTION_LESS = 2;
inline constexpr uint32_t COMPAREFUNCTION_EQUAL = 3;
inline constexpr uint32_t COMPAREFUNCTION_LEQUAL = 4;
inline constexpr uint32_t COMPAREFUNCTION_GREATER = 5;
inline constexpr uint32_t COMPAREFUNCTION_NOTEQUAL = 6;
inline constexpr uint32_t COMPAREFUNCTION_GEQUAL = 7;

// enum 3D_Logic_Op_Function
inline constexpr uint32_t LOGICOP_CLEAR = 0;
inline constexpr uint32_t LOGICOP_NOR = 1;
inline constexpr uint32_t LOGICOP_AND_INVERTED = 2;
inline constexpr uint32_t LOGICOP_COPY_INVERTED = 3;
inline constexpr uint32_t LOGICOP_AND_REVERSE = 4;
inline constexpr uint32_t LOGICOP_INVERT = 5;
inline constexpr uint32_t LOGICOP_XOR = 6;
inline constexpr uint32_t LOGICOP_NAND = 7;
inline constexpr uint32_t LOGICOP_AND = 8;
inline constexpr uint32_t LOGICOP_EQUIV = 9;
inline constexpr uint32_t LOGICOP_NOOP = 10;
inline constexpr uint32_t LOGICOP_OR_INVERTED = 11;
inline constexpr uint32_t LOGICOP_COPY = 12;
inline constexpr uint32_t LOGICOP_OR_REVERSE = 13;
inline constexpr uint32_t LOGICOP_OR = 14;
inline constexpr uint32_t LOGICOP_SET = 15;

// enum 3D_Prim_Topo_Type
inline constexpr uint32_t _3DPRIM_POINTLIST = 1;
inline constexpr uint32_t _3DPRIM_LINELIST = 2;
inline constexpr uint32_t _3DPRIM_LINESTRIP = 3;
inline constexpr uint32_t _3DPRIM_TRILIST = 4;
inline constexpr uint32_t _3DPRIM_TRISTRIP = 5;
inline constexpr uint32_t _3DPRIM_TRIFAN = 6;
inline constexpr uint32_t _3DPRIM_QUADLIST = 7;
inline constexpr uint32_t _3DPRIM_QUADSTRIP = 8;
inline constexpr uint32_t _3DPRIM_LINELIST_ADJ = 9;
inline constexpr uint32_t _3DPRIM_LINESTRIP_ADJ = 10;
inline constexpr uint32_t _3DPRIM_TRILIST_ADJ = 11;
inline constexpr uint32_t _3DPRIM_TRISTRIP_ADJ = 12;
inline constexpr uint32_t _3DPRIM_TRISTRIP_REVERSE = 13;
inline constexpr uint32_t _3DPRIM_POLYGON = 14;
inline constexpr uint32_t _3DPRIM_RECTLIST = 15;
inline constexpr uint32_t _3DPRIM_LINELOOP = 16;
inline constexpr uint32_t _3DPRIM_POINTLIST_BF = 17;
inline constexpr uint32_t _3DPRIM_LINESTRIP_CONT = 18;
inline constexpr uint32_t _3DPRIM_LINESTRIP_BF = 19;
inline constexpr uint32_t _3DPRIM_LINESTRIP_CONT_BF = 20;
inline constexpr uint32_t _3DPRIM_TRIFAN_NOSTIPPLE = 22;
inline constexpr uint32_t _3DPRIM_PATCHLIST_1 = 32;
inline constexpr uint32_t _3DPRIM_PATCHLIST_2 = 33;
inline constexpr uint32_t _3DPRIM_PATCHLIST_3 = 34;
inline constexpr uint32_t _3DPRIM_PATCHLIST_4 = 35;
inline constexpr uint32_t _3DPRIM_PATCHLIST_5 = 36;
inline constexpr uint32_t _3DPRIM_PATCHLIST_6 = 37;
inline constexpr uint32_t _3DPRIM_PATCHLIST_7 = 38;
inline constexpr uint32_t _3DPRIM_PATCHLIST_8 = 39;
inline constexpr uint32_t _3DPRIM_PATCHLIST_9 = 40;
inline constexpr uint32_t _3DPRIM_PATCHLIST_10 = 41;
inline constexpr uint32_t _3DPRIM_PATCHLIST_11 = 42;
inline constexpr uint32_t _3DPRIM_PATCHLIST_12 = 43;
inline constexpr uint32_t _3DPRIM_PATCHLIST_13 = 44;
inline constexpr uint32_t _3DPRIM_PATCHLIST_14 = 45;
inline constexpr uint32_t _3DPRIM_PATCHLIST_15 = 46;
inline constexpr uint32_t _3DPRIM_PATCHLIST_16 = 47;
inline constexpr uint32_t _3DPRIM_PATCHLIST_17 = 48;
inline constexpr uint32_t _3DPRIM_PATCHLIST_18 = 49;
inline constexpr uint32_t _3DPRIM_PATCHLIST_19 = 50;
inline constexpr uint32_t _3DPRIM_PATCHLIST_20 = 51;
inline constexpr uint32_t _3DPRIM_PATCHLIST_21 = 52;
inline constexpr uint32_t _3DPRIM_PATCHLIST_22 = 53;
inline constexpr uint32_t _3DPRIM_PATCHLIST_23 = 54;
inline constexpr uint32_t _3DPRIM_PATCHLIST_24 = 55;
inline constexpr uint32_t _3DPRIM_PATCHLIST_25 = 56;
inline constexpr uint32_t _3DPRIM_PATCHLIST_26 = 57;
inline constexpr uint32_t _3DPRIM_PATCHLIST_27 = 58;
inline constexpr uint32_t _3DPRIM_PATCHLIST_28 = 59;
inline constexpr uint32_t _3DPRIM_PATCHLIST_29 = 60;
inline constexpr uint32_t _3DPRIM_PATCHLIST_30 = 61;
inline constexpr uint32_t _3DPRIM_PATCHLIST_31 = 62;
inline constexpr uint32_t _3DPRIM_PATCHLIST_32 = 63;

// enum 3D_Stencil_Operation
inline constexpr uint32_t STENCILOP_KEEP = 0;
inline constexpr uint32_t STENCILOP_ZERO = 1;
inline constexpr uint32_t STENCILOP_REPLACE = 2;
inline constexpr uint32_t STENCILOP_INCRSAT = 3;
inline constexpr uint32_t STENCILOP_DECRSAT = 4;
inline constexpr uint32_t STENCILOP_INCR = 5;
inline constexpr uint32_t STENCILOP_DECR = 6;
inline constexpr uint32_t STENCILOP_INVERT = 7;

// enum 3D_Vertex_Component_Control
inline constexpr uint32_t VFCOMP_NOSTORE = 0;
inline constexpr uint32_t VFCOMP_STORE_SRC = 1;
inline constexpr uint32_t VFCOMP_STORE_0 = 2;
inline constexpr uint32_t VFCOMP_STORE_1_FP = 3;
inline constexpr uint32_t VFCOMP_STORE_1_INT = 4;
inline constexpr uint32_t VFCOMP_STORE_PID = 7;

// enum L1_CACHE_CONTROL
inline constexpr uint32_t L1CC_WBP = 0;
inline constexpr uint32_t L1CC_UC = 1;
inline constexpr uint32_t L1CC_WB = 2;
inline constexpr uint32_t L1CC_WT = 3;
inline constexpr uint32_t L1CC_WS = 4;

// enum PREF_SLM_ALLOCATION_SIZE
inline constexpr uint32_t SLM_ENCODES_0K = 0;
inline constexpr uint32_t SLM_ENCODES_16K = 1;
inline constexpr uint32_t SLM_ENCODES_32K = 2;
inline constexpr uint32_t SLM_ENCODES_64K = 3;
inline constexpr uint32_t SLM_ENCODES_96K = 4;
inline constexpr uint32_t SLM_ENCODES_128K = 5;
inline constexpr uint32_t SLM_ENCODES_160K = 6;
inline constexpr uint32_t SLM_ENCODES_192K = 7;
inline constexpr uint32_t SLM_ENCODES_224K = 8;
inline constexpr uint32_t SLM_ENCODES_256K = 9;
inline constexpr uint32_t SLM_ENCODES_384K = 10;

// enum STATE_SURFACE_TYPE
inline constexpr uint32_t SURFTYPE_1D = 0;
inline constexpr uint32_t SURFTYPE_2D = 1;
inline constexpr uint32_t SURFTYPE_3D = 2;
inline constexpr uint32_t SURFTYPE_CUBE = 3;
inline constexpr uint32_t SURFTYPE_BUFFER = 4;
inline constexpr uint32_t SURFTYPE_RES5 = 5;
inline constexpr uint32_t SURFTYPE_SCRATCH = 6;
inline constexpr uint32_t SURFTYPE_NULL = 7;

// enum Shader Channel Select
inline constexpr uint32_t SCS_ZERO = 0;
inline constexpr uint32_t SCS_ONE = 1;
inline constexpr uint32_t SCS_RED = 4;
inline constexpr uint32_t SCS_GREEN = 5;
inline constexpr uint32_t SCS_BLUE = 6;
inline constexpr uint32_t SCS_ALPHA = 7;

// enum Texture Coordinate Mode
inline constexpr uint32_t TCM_WRAP = 0;
inline constexpr uint32_t TCM_MIRROR = 1;
inline constexpr uint32_t TCM_CLAMP = 2;
inline constexpr uint32_t TCM_CUBE = 3;
inline constexpr uint32_t TCM_CLAMP_BORDER = 4;
inline constexpr uint32_t TCM_MIRROR_ONCE = 5;
inline constexpr uint32_t TCM_HALF_BORDER = 6;
inline constexpr uint32_t TCM_MIRROR_101 = 7;

// enum UNIFIED_COMPRESSION_FORMAT
inline constexpr uint32_t CMF_R8 = 0;
inline constexpr uint32_t CMF_R8_G8 = 1;
inline constexpr uint32_t CMF_R8_G8_B8_A8 = 2;
inline constexpr uint32_t CMF_R10_G10_B10_A2 = 3;
inline constexpr uint32_t CMF_R11_G11_B10 = 4;
inline constexpr uint32_t CMF_R16 = 5;
inline constexpr uint32_t CMF_R16_G16 = 6;
inline constexpr uint32_t CMF_R16_G16_B16_A16 = 7;
inline constexpr uint32_t CMF_R32 = 8;
inline constexpr uint32_t CMF_R32_G32 = 9;
inline constexpr uint32_t CMF_R32_G32_B32_A32 = 10;
inline constexpr uint32_t CMF_Y16_U16_Y16_V16 = 11;
inline constexpr uint32_t CMF_ML8 = 15;

// instruction MI_NOOP (gen60.xml)
struct MI_NOOP {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 1;
    uint32_t IdentificationNumber = 0;
    bool IdentificationNumberRegisterWriteEnable = false;
    uint32_t MICommandOpcode = 0;
    uint32_t CommandType = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(IdentificationNumber, 0, 21));
        dw[0] |= uint32_t(detail::u(IdentificationNumberRegisterWriteEnable, 22, 22));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction MI_BATCH_BUFFER_START (gen110.xml)
struct MI_BATCH_BUFFER_START {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t ASI_GGTT = 0;
    static constexpr uint32_t ASI_PPGTT = 1;
    static constexpr uint32_t Firstlevelbatch = 0;
    static constexpr uint32_t Secondlevelbatch = 1;
    uint32_t DWordLength = 1;
    uint32_t AddressSpaceIndicator = 0;
    bool ResourceStreamerEnable = false;
    bool PredicationEnable = false;
    uint32_t SecondLevelBatchBuffer = 0;
    uint32_t MICommandOpcode = 49;
    uint32_t CommandType = 0;
    uint64_t BatchBufferStartAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(AddressSpaceIndicator, 8, 8));
        dw[0] |= uint32_t(detail::u(ResourceStreamerEnable, 10, 10));
        dw[0] |= uint32_t(detail::u(PredicationEnable, 15, 15));
        dw[0] |= uint32_t(detail::u(SecondLevelBatchBuffer, 22, 22));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        detail::put2(dw + 1, detail::a(BatchBufferStartAddress, 2, 63));
    }
};

// instruction MI_BATCH_BUFFER_END (gen110.xml)
struct MI_BATCH_BUFFER_END {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 1;
    bool EndContext = false;
    uint32_t MICommandOpcode = 10;
    uint32_t CommandType = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(EndContext, 0, 0));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction MI_LOAD_REGISTER_IMM (gen110.xml)
struct MI_LOAD_REGISTER_IMM {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t ByteWriteDisables = 0;
    uint32_t AddCSMMIOStartOffset = 0;
    uint32_t MICommandOpcode = 34;
    uint32_t CommandType = 0;
    uint64_t RegisterOffset = 0;
    uint32_t DataDWord = 0;
    // variable length: 64-bit elements from dword 3 bit 0, appended by the caller:
    //   Register Offset (bits 2..22, offset)
    //   Data DWord (bits 32..63, uint)
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(ByteWriteDisables, 8, 11));
        dw[0] |= uint32_t(detail::u(AddCSMMIOStartOffset, 19, 19));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(RegisterOffset, 2, 22));
        dw[2] |= uint32_t(detail::u(DataDWord, 0, 31));
    }
};

// instruction MI_STORE_DATA_IMM (gen120.xml)
struct MI_STORE_DATA_IMM {
    static constexpr uint32_t kLength = 4;
    // fields extend beyond kLength: pack(dw, n) writes n (kLength..kMaxLength) dwords, the
    // parts beyond n are dropped; set DWordLength = n - kBias
    static constexpr uint32_t kMaxLength = 5;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 2;
    bool ForceWriteCompletionCheck = false;
    uint32_t StoreQword = 0;
    bool UseGlobalGTT = false;
    uint32_t MICommandOpcode = 32;
    uint32_t CommandType = 0;
    uint32_t CoreModeEnable = 0;
    uint64_t Address = 0;
    uint64_t ImmediateData = 0;
    void pack(uint32_t* dw, uint32_t n = kLength) const {
        for (uint32_t i = 0; i < n; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 9));
        dw[0] |= uint32_t(detail::u(ForceWriteCompletionCheck, 10, 10));
        dw[0] |= uint32_t(detail::u(StoreQword, 21, 21));
        dw[0] |= uint32_t(detail::u(UseGlobalGTT, 22, 22));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(CoreModeEnable, 0, 0));
        detail::put2(dw + 1, detail::a(Address, 2, 47));
        {
            const uint64_t v = detail::u(ImmediateData, 0, 63);
            dw[3] |= uint32_t(v);
            if (n > 4) dw[4] |= uint32_t(v >> 32);
        }
    }
};

// instruction MI_COPY_MEM_MEM (gen80.xml)
struct MI_COPY_MEM_MEM {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 3;
    bool UseGlobalGTTDestination = false;
    bool UseGlobalGTTSource = false;
    uint32_t MICommandOpcode = 46;
    uint32_t CommandType = 0;
    uint64_t DestinationMemoryAddress = 0;
    uint64_t SourceMemoryAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(UseGlobalGTTDestination, 21, 21));
        dw[0] |= uint32_t(detail::u(UseGlobalGTTSource, 22, 22));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        detail::put2(dw + 1, detail::a(DestinationMemoryAddress, 2, 63));
        detail::put2(dw + 3, detail::a(SourceMemoryAddress, 2, 63));
    }
};

// instruction MI_STORE_REGISTER_MEM (gen110.xml)
struct MI_STORE_REGISTER_MEM {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 2;
    uint32_t AddCSMMIOStartOffset = 0;
    bool PredicateEnable = false;
    bool UseGlobalGTT = false;
    uint32_t MICommandOpcode = 36;
    uint32_t CommandType = 0;
    uint64_t RegisterAddress = 0;
    uint64_t MemoryAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(AddCSMMIOStartOffset, 19, 19));
        dw[0] |= uint32_t(detail::u(PredicateEnable, 21, 21));
        dw[0] |= uint32_t(detail::u(UseGlobalGTT, 22, 22));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(RegisterAddress, 2, 22));
        detail::put2(dw + 2, detail::a(MemoryAddress, 2, 63));
    }
};

// instruction MI_LOAD_REGISTER_MEM (gen110.xml)
struct MI_LOAD_REGISTER_MEM {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 2;
    uint32_t AddCSMMIOStartOffset = 0;
    uint32_t AddLoopVariable = 0;
    bool AsyncModeEnable = false;
    bool UseGlobalGTT = false;
    uint32_t MICommandOpcode = 41;
    uint32_t CommandType = 0;
    uint64_t RegisterAddress = 0;
    uint64_t MemoryAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(AddCSMMIOStartOffset, 19, 19));
        dw[0] |= uint32_t(detail::u(AddLoopVariable, 20, 20));
        dw[0] |= uint32_t(detail::u(AsyncModeEnable, 21, 21));
        dw[0] |= uint32_t(detail::u(UseGlobalGTT, 22, 22));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(RegisterAddress, 2, 22));
        detail::put2(dw + 2, detail::a(MemoryAddress, 2, 63));
    }
};

// instruction MI_LOAD_REGISTER_REG (gen110.xml)
struct MI_LOAD_REGISTER_REG {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t AddCSMMIOStartOffsetSource = 0;
    uint32_t AddCSMMIOStartOffsetDestination = 0;
    uint32_t MICommandOpcode = 42;
    uint32_t CommandType = 0;
    uint64_t SourceRegisterAddress = 0;
    uint64_t DestinationRegisterAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(AddCSMMIOStartOffsetSource, 18, 18));
        dw[0] |= uint32_t(detail::u(AddCSMMIOStartOffsetDestination, 19, 19));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(SourceRegisterAddress, 2, 22));
        dw[2] |= uint32_t(detail::a(DestinationRegisterAddress, 2, 22));
    }
};

// struct MI_MATH_ALU_INSTRUCTION (gen125.xml)
struct MI_MATH_ALU_INSTRUCTION {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t MI_ALU_REG0 = 0;
    static constexpr uint32_t MI_ALU_REG1 = 1;
    static constexpr uint32_t MI_ALU_REG2 = 2;
    static constexpr uint32_t MI_ALU_REG3 = 3;
    static constexpr uint32_t MI_ALU_REG4 = 4;
    static constexpr uint32_t MI_ALU_REG5 = 5;
    static constexpr uint32_t MI_ALU_REG6 = 6;
    static constexpr uint32_t MI_ALU_REG7 = 7;
    static constexpr uint32_t MI_ALU_REG8 = 8;
    static constexpr uint32_t MI_ALU_REG9 = 9;
    static constexpr uint32_t MI_ALU_REG10 = 10;
    static constexpr uint32_t MI_ALU_REG11 = 11;
    static constexpr uint32_t MI_ALU_REG12 = 12;
    static constexpr uint32_t MI_ALU_REG13 = 13;
    static constexpr uint32_t MI_ALU_REG14 = 14;
    static constexpr uint32_t MI_ALU_REG15 = 15;
    static constexpr uint32_t MI_ALU_SRCA = 32;
    static constexpr uint32_t MI_ALU_SRCB = 33;
    static constexpr uint32_t MI_ALU_ACCU = 49;
    static constexpr uint32_t MI_ALU_ZF = 50;
    static constexpr uint32_t MI_ALU_CF = 51;
    static constexpr uint32_t MI_ALU_NOOP = 0;
    static constexpr uint32_t MI_ALU_FENCE_RD = 1;
    static constexpr uint32_t MI_ALU_FENCE_WR = 2;
    static constexpr uint32_t MI_ALU_LOAD = 128;
    static constexpr uint32_t MI_ALU_LOADINV = 1152;
    static constexpr uint32_t MI_ALU_LOAD0 = 129;
    static constexpr uint32_t MI_ALU_LOAD1 = 1153;
    static constexpr uint32_t MI_ALU_LOADIND = 130;
    static constexpr uint32_t MI_ALU_ADD = 256;
    static constexpr uint32_t MI_ALU_SUB = 257;
    static constexpr uint32_t MI_ALU_AND = 258;
    static constexpr uint32_t MI_ALU_OR = 259;
    static constexpr uint32_t MI_ALU_XOR = 260;
    static constexpr uint32_t MI_ALU_SHL = 261;
    static constexpr uint32_t MI_ALU_SHR = 262;
    static constexpr uint32_t MI_ALU_SAR = 263;
    static constexpr uint32_t MI_ALU_STORE = 384;
    static constexpr uint32_t MI_ALU_STOREINV = 1408;
    static constexpr uint32_t MI_ALU_STOREIND = 385;
    uint32_t Operand2 = 0;
    uint32_t Operand1 = 0;
    uint32_t ALUOpcode = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(Operand2, 0, 9));
        dw[0] |= uint32_t(detail::u(Operand1, 10, 19));
        dw[0] |= uint32_t(detail::u(ALUOpcode, 20, 31));
    }
};

// instruction MI_MATH (gen125.xml)
struct MI_MATH {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t MOCS = 0;
    bool PredicationEnable = false;
    uint32_t MICommandOpcode = 26;
    uint32_t CommandType = 0;
    // variable length: 32-bit elements from dword 1 bit 0, appended by the caller:
    //   Instruction (bits 0..31, MI_MATH_ALU_INSTRUCTION)
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(MOCS, 8, 14));
        dw[0] |= uint32_t(detail::u(PredicationEnable, 15, 15));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction MI_PREDICATE (gen70.xml)
struct MI_PREDICATE {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 1;
    static constexpr uint32_t COMPARE_TRUE = 0;
    static constexpr uint32_t COMPARE_FALSE = 1;
    static constexpr uint32_t COMPARE_SRCS_EQUAL = 2;
    static constexpr uint32_t COMPARE_DELTAS_EQUAL = 3;
    static constexpr uint32_t COMBINE_SET = 0;
    static constexpr uint32_t COMBINE_AND = 1;
    static constexpr uint32_t COMBINE_OR = 2;
    static constexpr uint32_t COMBINE_XOR = 3;
    static constexpr uint32_t LOAD_KEEP = 0;
    static constexpr uint32_t LOAD_LOAD = 2;
    static constexpr uint32_t LOAD_LOADINV = 3;
    uint32_t CompareOperation = 0;
    uint32_t CombineOperation = 0;
    uint32_t LoadOperation = 0;
    uint32_t MICommandOpcode = 12;
    uint32_t CommandType = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(CompareOperation, 0, 1));
        dw[0] |= uint32_t(detail::u(CombineOperation, 3, 4));
        dw[0] |= uint32_t(detail::u(LoadOperation, 6, 7));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction MI_FLUSH_DW (gen125.xml)
struct MI_FLUSH_DW {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t NoWrite = 0;
    static constexpr uint32_t WriteImmediateData = 1;
    static constexpr uint32_t WriteTimestamp = 3;
    static constexpr uint32_t DAT_PPGTT = 0;
    static constexpr uint32_t DAT_GGTT = 1;
    uint32_t DWordLength = 3;
    bool VideoPipelineCacheInvalidate = false;
    bool NotifyEnable = false;
    bool FlushLLC = false;
    uint32_t PostSyncOperation = 0;
    bool FlushCCS = false;
    bool TLBInvalidate = false;
    uint32_t StoreDataIndex = 0;
    uint32_t MICommandOpcode = 38;
    uint32_t CommandType = 0;
    uint32_t DestinationAddressType = 0;
    uint64_t Address = 0;
    uint64_t ImmediateData = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 5));
        dw[0] |= uint32_t(detail::u(VideoPipelineCacheInvalidate, 7, 7));
        dw[0] |= uint32_t(detail::u(NotifyEnable, 8, 8));
        dw[0] |= uint32_t(detail::u(FlushLLC, 9, 9));
        dw[0] |= uint32_t(detail::u(PostSyncOperation, 14, 15));
        dw[0] |= uint32_t(detail::u(FlushCCS, 16, 16));
        dw[0] |= uint32_t(detail::u(TLBInvalidate, 18, 18));
        dw[0] |= uint32_t(detail::u(StoreDataIndex, 21, 21));
        dw[0] |= uint32_t(detail::u(MICommandOpcode, 23, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DestinationAddressType, 2, 2));
        detail::put2(dw + 1, detail::a(Address, 3, 47));
        detail::put2(dw + 3, detail::u(ImmediateData, 0, 63));
    }
};

// instruction PIPE_CONTROL (xe2.xml)
struct PIPE_CONTROL {
    static constexpr uint32_t kLength = 6;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t NoWrite = 0;
    static constexpr uint32_t WriteImmediateData = 1;
    static constexpr uint32_t WritePSDepthCount = 2;
    static constexpr uint32_t WriteTimestamp = 3;
    static constexpr uint32_t NoLRIOperation = 0;
    static constexpr uint32_t MMIOWriteImmediateData = 1;
    static constexpr uint32_t DAT_PPGTT = 0;
    static constexpr uint32_t DAT_GGTT = 1;
    uint32_t DWordLength = 4;
    bool HDCPipelineFlushEnable = false;
    bool L3ReadOnlyCacheInvalidationEnable = false;
    bool UntypedDataPortCacheFlushEnable = false;
    bool CCSFlushEnable = false;
    uint32_t _3DCommandSubOpcode = 0;
    uint32_t _3DCommandOpcode = 2;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool DepthCacheFlushEnable = false;
    bool StallAtPixelScoreboard = false;
    bool StateCacheInvalidationEnable = false;
    bool ConstantCacheInvalidationEnable = false;
    bool VFCacheInvalidationEnable = false;
    bool ForceDeviceCoherency = false;
    bool PipeControlFlushEnable = false;
    bool NotifyEnable = false;
    bool IndirectStatePointersDisable = false;
    bool TextureCacheInvalidationEnable = false;
    bool InstructionCacheInvalidateEnable = false;
    bool RenderTargetCacheFlushEnable = false;
    bool DepthStallEnable = false;
    uint32_t PostSyncOperation = 0;
    bool PSSStallSyncEnable = false;
    bool TLBInvalidate = false;
    bool DepthStallSyncEnable = false;
    bool CommandStreamerStallEnable = false;
    uint32_t StoreDataIndex = 0;
    bool ProtectedMemoryEnable = false;
    uint32_t LRIPostSyncOperation = 0;
    uint32_t DestinationAddressType = 0;
    bool FlushLLC = false;
    bool ProtectedMemoryDisable = false;
    bool CommandCacheInvalidateEnable = false;
    uint64_t Address = 0;
    uint64_t ImmediateData = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(HDCPipelineFlushEnable, 9, 9));
        dw[0] |= uint32_t(detail::u(L3ReadOnlyCacheInvalidationEnable, 10, 10));
        dw[0] |= uint32_t(detail::u(UntypedDataPortCacheFlushEnable, 11, 11));
        dw[0] |= uint32_t(detail::u(CCSFlushEnable, 13, 13));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DepthCacheFlushEnable, 0, 0));
        dw[1] |= uint32_t(detail::u(StallAtPixelScoreboard, 1, 1));
        dw[1] |= uint32_t(detail::u(StateCacheInvalidationEnable, 2, 2));
        dw[1] |= uint32_t(detail::u(ConstantCacheInvalidationEnable, 3, 3));
        dw[1] |= uint32_t(detail::u(VFCacheInvalidationEnable, 4, 4));
        dw[1] |= uint32_t(detail::u(ForceDeviceCoherency, 5, 5));
        dw[1] |= uint32_t(detail::u(PipeControlFlushEnable, 7, 7));
        dw[1] |= uint32_t(detail::u(NotifyEnable, 8, 8));
        dw[1] |= uint32_t(detail::u(IndirectStatePointersDisable, 9, 9));
        dw[1] |= uint32_t(detail::u(TextureCacheInvalidationEnable, 10, 10));
        dw[1] |= uint32_t(detail::u(InstructionCacheInvalidateEnable, 11, 11));
        dw[1] |= uint32_t(detail::u(RenderTargetCacheFlushEnable, 12, 12));
        dw[1] |= uint32_t(detail::u(DepthStallEnable, 13, 13));
        dw[1] |= uint32_t(detail::u(PostSyncOperation, 14, 15));
        dw[1] |= uint32_t(detail::u(PSSStallSyncEnable, 17, 17));
        dw[1] |= uint32_t(detail::u(TLBInvalidate, 18, 18));
        dw[1] |= uint32_t(detail::u(DepthStallSyncEnable, 19, 19));
        dw[1] |= uint32_t(detail::u(CommandStreamerStallEnable, 20, 20));
        dw[1] |= uint32_t(detail::u(StoreDataIndex, 21, 21));
        dw[1] |= uint32_t(detail::u(ProtectedMemoryEnable, 22, 22));
        dw[1] |= uint32_t(detail::u(LRIPostSyncOperation, 23, 23));
        dw[1] |= uint32_t(detail::u(DestinationAddressType, 24, 24));
        dw[1] |= uint32_t(detail::u(FlushLLC, 26, 26));
        dw[1] |= uint32_t(detail::u(ProtectedMemoryDisable, 27, 27));
        dw[1] |= uint32_t(detail::u(CommandCacheInvalidateEnable, 29, 29));
        detail::put2(dw + 2, detail::a(Address, 2, 47));
        detail::put2(dw + 4, detail::u(ImmediateData, 0, 63));
    }
};

// instruction PIPELINE_SELECT (xe2.xml)
struct PIPELINE_SELECT {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 1;
    static constexpr uint32_t _3D = 0;
    static constexpr uint32_t Media = 1;
    static constexpr uint32_t GPGPU = 2;
    uint32_t PipelineSelection = 0;
    uint32_t MaskBits = 0;
    uint32_t _3DCommandSubOpcode = 4;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 1;
    uint32_t CommandType = 3;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(PipelineSelection, 0, 1));
        dw[0] |= uint32_t(detail::u(MaskBits, 8, 15));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction STATE_BASE_ADDRESS (gen125.xml)
struct STATE_BASE_ADDRESS {
    static constexpr uint32_t kLength = 22;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t L1CC_WBP = 0;
    static constexpr uint32_t L1CC_UC = 1;
    static constexpr uint32_t L1CC_WB = 2;
    static constexpr uint32_t L1CC_WT = 3;
    static constexpr uint32_t L1CC_WS = 4;
    uint32_t DWordLength = 20;
    uint32_t _3DCommandSubOpcode = 1;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 0;
    uint32_t CommandType = 3;
    bool GeneralStateBaseAddressModifyEnable = false;
    uint32_t GeneralStateMOCS = 0;
    uint64_t GeneralStateBaseAddress = 0;
    uint32_t StatelessDataPortAccessMOCS = 0;
    uint32_t L1CacheControl = 0;
    bool SurfaceStateBaseAddressModifyEnable = false;
    uint32_t SurfaceStateMOCS = 0;
    uint64_t SurfaceStateBaseAddress = 0;
    bool DynamicStateBaseAddressModifyEnable = false;
    uint32_t DynamicStateMOCS = 0;
    uint64_t DynamicStateBaseAddress = 0;
    bool IndirectObjectBaseAddressModifyEnable = false;
    uint32_t IndirectObjectMOCS = 0;
    uint64_t IndirectObjectBaseAddress = 0;
    bool InstructionBaseAddressModifyEnable = false;
    uint32_t InstructionMOCS = 0;
    uint64_t InstructionBaseAddress = 0;
    bool GeneralStateBufferSizeModifyEnable = false;
    uint32_t GeneralStateBufferSize = 0;
    bool DynamicStateBufferSizeModifyEnable = false;
    uint32_t DynamicStateBufferSize = 0;
    bool IndirectObjectBufferSizeModifyEnable = false;
    uint32_t IndirectObjectBufferSize = 0;
    bool InstructionBuffersizeModifyEnable = false;
    uint32_t InstructionBufferSize = 0;
    bool BindlessSurfaceStateBaseAddressModifyEnable = false;
    uint32_t BindlessSurfaceStateMOCS = 0;
    uint64_t BindlessSurfaceStateBaseAddress = 0;
    uint32_t BindlessSurfaceStateSize = 0;
    bool BindlessSamplerStateBaseAddressModifyEnable = false;
    uint32_t BindlessSamplerStateMOCS = 0;
    uint64_t BindlessSamplerStateBaseAddress = 0;
    uint32_t BindlessSamplerStateBufferSize = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(GeneralStateBaseAddressModifyEnable, 0, 0));
        dw[1] |= uint32_t(detail::u(GeneralStateMOCS, 4, 10));
        detail::put2(dw + 1, detail::a(GeneralStateBaseAddress, 12, 63));
        dw[3] |= uint32_t(detail::u(StatelessDataPortAccessMOCS, 16, 22));
        dw[3] |= uint32_t(detail::u(L1CacheControl, 23, 25));
        dw[4] |= uint32_t(detail::u(SurfaceStateBaseAddressModifyEnable, 0, 0));
        dw[4] |= uint32_t(detail::u(SurfaceStateMOCS, 4, 10));
        detail::put2(dw + 4, detail::a(SurfaceStateBaseAddress, 12, 63));
        dw[6] |= uint32_t(detail::u(DynamicStateBaseAddressModifyEnable, 0, 0));
        dw[6] |= uint32_t(detail::u(DynamicStateMOCS, 4, 10));
        detail::put2(dw + 6, detail::a(DynamicStateBaseAddress, 12, 63));
        dw[8] |= uint32_t(detail::u(IndirectObjectBaseAddressModifyEnable, 0, 0));
        dw[8] |= uint32_t(detail::u(IndirectObjectMOCS, 4, 10));
        detail::put2(dw + 8, detail::a(IndirectObjectBaseAddress, 12, 63));
        dw[10] |= uint32_t(detail::u(InstructionBaseAddressModifyEnable, 0, 0));
        dw[10] |= uint32_t(detail::u(InstructionMOCS, 4, 10));
        detail::put2(dw + 10, detail::a(InstructionBaseAddress, 12, 63));
        dw[12] |= uint32_t(detail::u(GeneralStateBufferSizeModifyEnable, 0, 0));
        dw[12] |= uint32_t(detail::u(GeneralStateBufferSize, 12, 31));
        dw[13] |= uint32_t(detail::u(DynamicStateBufferSizeModifyEnable, 0, 0));
        dw[13] |= uint32_t(detail::u(DynamicStateBufferSize, 12, 31));
        dw[14] |= uint32_t(detail::u(IndirectObjectBufferSizeModifyEnable, 0, 0));
        dw[14] |= uint32_t(detail::u(IndirectObjectBufferSize, 12, 31));
        dw[15] |= uint32_t(detail::u(InstructionBuffersizeModifyEnable, 0, 0));
        dw[15] |= uint32_t(detail::u(InstructionBufferSize, 12, 31));
        dw[16] |= uint32_t(detail::u(BindlessSurfaceStateBaseAddressModifyEnable, 0, 0));
        dw[16] |= uint32_t(detail::u(BindlessSurfaceStateMOCS, 4, 10));
        detail::put2(dw + 16, detail::a(BindlessSurfaceStateBaseAddress, 12, 63));
        dw[18] |= uint32_t(detail::u(BindlessSurfaceStateSize, 0, 31));
        dw[19] |= uint32_t(detail::u(BindlessSamplerStateBaseAddressModifyEnable, 0, 0));
        dw[19] |= uint32_t(detail::u(BindlessSamplerStateMOCS, 4, 10));
        detail::put2(dw + 19, detail::a(BindlessSamplerStateBaseAddress, 12, 63));
        dw[21] |= uint32_t(detail::u(BindlessSamplerStateBufferSize, 12, 31));
    }
};

// instruction STATE_SIP (gen125.xml)
struct STATE_SIP {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 2;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 0;
    uint32_t CommandType = 3;
    uint64_t SystemInstructionPointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        detail::put2(dw + 1, detail::a(SystemInstructionPointer, 4, 63));
    }
};

// instruction 3DSTATE_BINDING_TABLE_POOL_ALLOC (gen125.xml)
struct T3DSTATE_BINDING_TABLE_POOL_ALLOC {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t NoValidData = 0;
    uint32_t DWordLength = 2;
    uint32_t _3DCommandSubOpcode = 25;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t MOCS = 0;
    uint64_t BindingTablePoolBaseAddress = 0;
    uint32_t BindingTablePoolBufferSize = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(MOCS, 0, 6));
        detail::put2(dw + 1, detail::a(BindingTablePoolBaseAddress, 12, 63));
        dw[3] |= uint32_t(detail::u(BindingTablePoolBufferSize, 12, 31));
    }
};

// instruction 3DSTATE_VF (gen125.xml)
struct T3DSTATE_VF {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    bool IndexedDrawCutIndexEnable = false;
    bool ComponentPackingEnable = false;
    bool SequentialDrawCutIndexEnable = false;
    bool VertexIDOffsetEnable = false;
    bool GeometryDistributionEnable = false;
    uint32_t _3DCommandSubOpcode = 12;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t CutIndex = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(IndexedDrawCutIndexEnable, 8, 8));
        dw[0] |= uint32_t(detail::u(ComponentPackingEnable, 9, 9));
        dw[0] |= uint32_t(detail::u(SequentialDrawCutIndexEnable, 10, 10));
        dw[0] |= uint32_t(detail::u(VertexIDOffsetEnable, 11, 11));
        dw[0] |= uint32_t(detail::u(GeometryDistributionEnable, 12, 12));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(CutIndex, 0, 31));
    }
};

// instruction 3DSTATE_VF_STATISTICS (gen45.xml)
struct T3DSTATE_VF_STATISTICS {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 1;
    bool StatisticsEnable = false;
    uint32_t _3DCommandSubOpcode = 11;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 1;
    uint32_t CommandType = 3;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(StatisticsEnable, 0, 0));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction 3DSTATE_VF_TOPOLOGY (gen80.xml)
struct T3DSTATE_VF_TOPOLOGY {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 75;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t PrimitiveTopologyType = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(PrimitiveTopologyType, 0, 5));
    }
};

// instruction 3DSTATE_VF_INSTANCING (gen80.xml)
struct T3DSTATE_VF_INSTANCING {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 73;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t VertexElementIndex = 0;
    bool InstancingEnable = false;
    uint32_t InstanceDataStepRate = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(VertexElementIndex, 0, 5));
        dw[1] |= uint32_t(detail::u(InstancingEnable, 8, 8));
        dw[2] |= uint32_t(detail::u(InstanceDataStepRate, 0, 31));
    }
};

// instruction 3DSTATE_VF_SGVS (gen80.xml)
struct T3DSTATE_VF_SGVS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t COMP_0 = 0;
    static constexpr uint32_t COMP_1 = 1;
    static constexpr uint32_t COMP_2 = 2;
    static constexpr uint32_t COMP_3 = 3;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 74;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t VertexIDElementOffset = 0;
    uint32_t VertexIDComponentNumber = 0;
    bool VertexIDEnable = false;
    uint32_t InstanceIDElementOffset = 0;
    uint32_t InstanceIDComponentNumber = 0;
    bool InstanceIDEnable = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(VertexIDElementOffset, 0, 5));
        dw[1] |= uint32_t(detail::u(VertexIDComponentNumber, 13, 14));
        dw[1] |= uint32_t(detail::u(VertexIDEnable, 15, 15));
        dw[1] |= uint32_t(detail::u(InstanceIDElementOffset, 16, 21));
        dw[1] |= uint32_t(detail::u(InstanceIDComponentNumber, 29, 30));
        dw[1] |= uint32_t(detail::u(InstanceIDEnable, 31, 31));
    }
};

// instruction 3DSTATE_VF_SGVS_2 (gen125.xml)
struct T3DSTATE_VF_SGVS_2 {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t VERTEX_LOCATION = 1;
    static constexpr uint32_t XP0_PARAMETER = 0;
    static constexpr uint32_t COMP_0 = 0;
    static constexpr uint32_t COMP_1 = 1;
    static constexpr uint32_t COMP_2 = 2;
    static constexpr uint32_t COMP_3 = 3;
    static constexpr uint32_t StartingInstanceLocation = 1;
    static constexpr uint32_t XP1_PARAMETER = 0;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 86;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t XP0ElementOffset = 0;
    uint32_t XP0SourceSelect = 0;
    uint32_t XP0ComponentNumber = 0;
    uint32_t XP0Enable = 0;
    uint32_t XP1ElementOffset = 0;
    uint32_t XP1SourceSelect = 0;
    uint32_t XP1ComponentNumber = 0;
    uint32_t XP1Enable = 0;
    uint32_t XP2ElementOffset = 0;
    uint32_t XP2ComponentNumber = 0;
    uint32_t XP2Enable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(XP0ElementOffset, 0, 5));
        dw[1] |= uint32_t(detail::u(XP0SourceSelect, 12, 12));
        dw[1] |= uint32_t(detail::u(XP0ComponentNumber, 13, 14));
        dw[1] |= uint32_t(detail::u(XP0Enable, 15, 15));
        dw[1] |= uint32_t(detail::u(XP1ElementOffset, 16, 21));
        dw[1] |= uint32_t(detail::u(XP1SourceSelect, 28, 28));
        dw[1] |= uint32_t(detail::u(XP1ComponentNumber, 29, 30));
        dw[1] |= uint32_t(detail::u(XP1Enable, 31, 31));
        dw[2] |= uint32_t(detail::u(XP2ElementOffset, 0, 5));
        dw[2] |= uint32_t(detail::u(XP2ComponentNumber, 13, 14));
        dw[2] |= uint32_t(detail::u(XP2Enable, 15, 15));
    }
};

// struct VERTEX_BUFFER_STATE (gen120.xml)
struct VERTEX_BUFFER_STATE {
    static constexpr uint32_t kLength = 4;
    uint32_t BufferPitch = 0;
    bool NullVertexBuffer = false;
    bool AddressModifyEnable = false;
    uint32_t MOCS = 0;
    bool L3BypassDisable = false;
    uint32_t VertexBufferIndex = 0;
    uint64_t BufferStartingAddress = 0;
    uint32_t BufferSize = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(BufferPitch, 0, 11));
        dw[0] |= uint32_t(detail::u(NullVertexBuffer, 13, 13));
        dw[0] |= uint32_t(detail::u(AddressModifyEnable, 14, 14));
        dw[0] |= uint32_t(detail::u(MOCS, 16, 22));
        dw[0] |= uint32_t(detail::u(L3BypassDisable, 25, 25));
        dw[0] |= uint32_t(detail::u(VertexBufferIndex, 26, 31));
        detail::put2(dw + 1, detail::a(BufferStartingAddress, 0, 63));
        dw[3] |= uint32_t(detail::u(BufferSize, 0, 31));
    }
};

// instruction 3DSTATE_VERTEX_BUFFERS (gen40.xml)
struct T3DSTATE_VERTEX_BUFFERS {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 3;
    uint32_t _3DCommandSubOpcode = 8;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    // variable length: 128-bit elements from dword 1 bit 0, appended by the caller:
    //   Vertex Buffer State (bits 0..127, VERTEX_BUFFER_STATE)
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// struct VERTEX_ELEMENT_STATE (gen60.xml)
struct VERTEX_ELEMENT_STATE {
    static constexpr uint32_t kLength = 2;
    uint32_t SourceElementOffset = 0;
    bool EdgeFlagEnable = false;
    uint32_t SourceElementFormat = 0;
    bool Valid = false;
    uint32_t VertexBufferIndex = 0;
    uint32_t Component3Control = 0;
    uint32_t Component2Control = 0;
    uint32_t Component1Control = 0;
    uint32_t Component0Control = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(SourceElementOffset, 0, 11));
        dw[0] |= uint32_t(detail::u(EdgeFlagEnable, 15, 15));
        dw[0] |= uint32_t(detail::u(SourceElementFormat, 16, 24));
        dw[0] |= uint32_t(detail::u(Valid, 25, 25));
        dw[0] |= uint32_t(detail::u(VertexBufferIndex, 26, 31));
        dw[1] |= uint32_t(detail::u(Component3Control, 16, 18));
        dw[1] |= uint32_t(detail::u(Component2Control, 20, 22));
        dw[1] |= uint32_t(detail::u(Component1Control, 24, 26));
        dw[1] |= uint32_t(detail::u(Component0Control, 28, 30));
    }
};

// instruction 3DSTATE_VERTEX_ELEMENTS (gen40.xml)
struct T3DSTATE_VERTEX_ELEMENTS {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 9;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    // variable length: 64-bit elements from dword 1 bit 0, appended by the caller:
    //   Element (bits 0..63, VERTEX_ELEMENT_STATE)
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction 3DSTATE_INDEX_BUFFER (gen120.xml)
struct T3DSTATE_INDEX_BUFFER {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t INDEX_BYTE = 0;
    static constexpr uint32_t INDEX_WORD = 1;
    static constexpr uint32_t INDEX_DWORD = 2;
    uint32_t DWordLength = 3;
    uint32_t _3DCommandSubOpcode = 10;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t MOCS = 0;
    uint32_t IndexFormat = 0;
    bool L3BypassDisable = false;
    uint64_t BufferStartingAddress = 0;
    uint32_t BufferSize = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(MOCS, 0, 6));
        dw[1] |= uint32_t(detail::u(IndexFormat, 8, 9));
        dw[1] |= uint32_t(detail::u(L3BypassDisable, 11, 11));
        detail::put2(dw + 2, detail::a(BufferStartingAddress, 0, 63));
        dw[4] |= uint32_t(detail::u(BufferSize, 0, 31));
    }
};

// instruction 3DSTATE_URB_VS (gen80.xml)
struct T3DSTATE_URB_VS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 48;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t VSNumberofURBEntries = 0;
    uint32_t VSURBEntryAllocationSize = 0;
    uint32_t VSURBStartingAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(VSNumberofURBEntries, 0, 15));
        dw[1] |= uint32_t(detail::u(VSURBEntryAllocationSize, 16, 24));
        dw[1] |= uint32_t(detail::u(VSURBStartingAddress, 25, 31));
    }
};

// instruction 3DSTATE_URB_HS (gen80.xml)
struct T3DSTATE_URB_HS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 49;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t HSNumberofURBEntries = 0;
    uint32_t HSURBEntryAllocationSize = 0;
    uint32_t HSURBStartingAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(HSNumberofURBEntries, 0, 15));
        dw[1] |= uint32_t(detail::u(HSURBEntryAllocationSize, 16, 24));
        dw[1] |= uint32_t(detail::u(HSURBStartingAddress, 25, 31));
    }
};

// instruction 3DSTATE_URB_DS (gen80.xml)
struct T3DSTATE_URB_DS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 50;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t DSNumberofURBEntries = 0;
    uint32_t DSURBEntryAllocationSize = 0;
    uint32_t DSURBStartingAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DSNumberofURBEntries, 0, 15));
        dw[1] |= uint32_t(detail::u(DSURBEntryAllocationSize, 16, 24));
        dw[1] |= uint32_t(detail::u(DSURBStartingAddress, 25, 31));
    }
};

// instruction 3DSTATE_URB_GS (gen80.xml)
struct T3DSTATE_URB_GS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 51;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t GSNumberofURBEntries = 0;
    uint32_t GSURBEntryAllocationSize = 0;
    uint32_t GSURBStartingAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(GSNumberofURBEntries, 0, 15));
        dw[1] |= uint32_t(detail::u(GSURBEntryAllocationSize, 16, 24));
        dw[1] |= uint32_t(detail::u(GSURBStartingAddress, 25, 31));
    }
};

// instruction 3DSTATE_PUSH_CONSTANT_ALLOC_VS (gen75.xml)
struct T3DSTATE_PUSH_CONSTANT_ALLOC_VS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 18;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ConstantBufferSize = 0;
    uint32_t ConstantBufferOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ConstantBufferSize, 0, 5));
        dw[1] |= uint32_t(detail::u(ConstantBufferOffset, 16, 20));
    }
};

// instruction 3DSTATE_PUSH_CONSTANT_ALLOC_HS (gen75.xml)
struct T3DSTATE_PUSH_CONSTANT_ALLOC_HS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 19;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ConstantBufferSize = 0;
    uint32_t ConstantBufferOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ConstantBufferSize, 0, 5));
        dw[1] |= uint32_t(detail::u(ConstantBufferOffset, 16, 20));
    }
};

// instruction 3DSTATE_PUSH_CONSTANT_ALLOC_DS (gen75.xml)
struct T3DSTATE_PUSH_CONSTANT_ALLOC_DS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 20;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ConstantBufferSize = 0;
    uint32_t ConstantBufferOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ConstantBufferSize, 0, 5));
        dw[1] |= uint32_t(detail::u(ConstantBufferOffset, 16, 20));
    }
};

// instruction 3DSTATE_PUSH_CONSTANT_ALLOC_GS (gen75.xml)
struct T3DSTATE_PUSH_CONSTANT_ALLOC_GS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 21;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ConstantBufferSize = 0;
    uint32_t ConstantBufferOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ConstantBufferSize, 0, 5));
        dw[1] |= uint32_t(detail::u(ConstantBufferOffset, 16, 20));
    }
};

// instruction 3DSTATE_VS (xe2.xml)
struct T3DSTATE_VS {
    static constexpr uint32_t kLength = 9;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t IEEE754 = 0;
    static constexpr uint32_t Alternate = 1;
    static constexpr uint32_t Normal = 0;
    static constexpr uint32_t High = 1;
    static constexpr uint32_t NoSamplers = 0;
    static constexpr uint32_t _14Samplers = 1;
    static constexpr uint32_t _58Samplers = 2;
    static constexpr uint32_t _912Samplers = 3;
    static constexpr uint32_t _1316Samplers = 4;
    static constexpr uint32_t Dmask = 0;
    uint32_t DWordLength = 7;
    uint32_t _3DCommandSubOpcode = 16;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t KernelStartPointer = 0;
    bool SoftwareExceptionEnable = false;
    bool AccessesUAV = false;
    bool IllegalOpcodeExceptionEnable = false;
    uint32_t FloatingPointMode = 0;
    uint32_t ThreadDispatchPriority = 0;
    uint32_t BindingTableEntryCount = 0;
    uint32_t SamplerCount = 0;
    uint32_t VectorMaskEnable = 0;
    uint32_t ScratchSpaceBuffer = 0;
    uint32_t VertexURBEntryReadOffset = 0;
    uint32_t VertexURBEntryReadLength = 0;
    uint32_t DispatchGRFStartRegisterForURBData = 0;
    bool Enable = false;
    bool VertexCacheDisable = false;
    bool SIMD8SingleInstanceDispatchEnable = false;
    bool StatisticsEnable = false;
    uint32_t MaximumNumberofThreads = 0;
    uint32_t UserClipDistanceCullTestEnableBitmask = 0;
    uint32_t UserClipDistanceClipTestEnableBitmask = 0;
    uint32_t VertexURBEntryOutputLength = 0;
    uint32_t VertexURBEntryOutputReadOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        detail::put2(dw + 1, detail::a(KernelStartPointer, 6, 63));
        dw[3] |= uint32_t(detail::u(SoftwareExceptionEnable, 7, 7));
        dw[3] |= uint32_t(detail::u(AccessesUAV, 12, 12));
        dw[3] |= uint32_t(detail::u(IllegalOpcodeExceptionEnable, 13, 13));
        dw[3] |= uint32_t(detail::u(FloatingPointMode, 16, 16));
        dw[3] |= uint32_t(detail::u(ThreadDispatchPriority, 17, 17));
        dw[3] |= uint32_t(detail::u(BindingTableEntryCount, 18, 25));
        dw[3] |= uint32_t(detail::u(SamplerCount, 27, 29));
        dw[3] |= uint32_t(detail::u(VectorMaskEnable, 30, 30));
        dw[4] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
        dw[6] |= uint32_t(detail::u(VertexURBEntryReadOffset, 4, 9));
        dw[6] |= uint32_t(detail::u(VertexURBEntryReadLength, 11, 16));
        dw[6] |= uint32_t(detail::u(DispatchGRFStartRegisterForURBData, 20, 24));
        dw[7] |= uint32_t(detail::u(Enable, 0, 0));
        dw[7] |= uint32_t(detail::u(VertexCacheDisable, 1, 1));
        dw[7] |= uint32_t(detail::u(SIMD8SingleInstanceDispatchEnable, 9, 9));
        dw[7] |= uint32_t(detail::u(StatisticsEnable, 10, 10));
        dw[7] |= uint32_t(detail::u(MaximumNumberofThreads, 22, 31));
        dw[8] |= uint32_t(detail::u(UserClipDistanceCullTestEnableBitmask, 0, 7));
        dw[8] |= uint32_t(detail::u(UserClipDistanceClipTestEnableBitmask, 8, 15));
        dw[8] |= uint32_t(detail::u(VertexURBEntryOutputLength, 16, 20));
        dw[8] |= uint32_t(detail::u(VertexURBEntryOutputReadOffset, 21, 26));
    }
};

// instruction 3DSTATE_HS (xe2.xml)
struct T3DSTATE_HS {
    static constexpr uint32_t kLength = 8;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t IEEE754 = 0;
    static constexpr uint32_t alternate = 1;
    static constexpr uint32_t Normal = 0;
    static constexpr uint32_t High = 1;
    static constexpr uint32_t NoSamplers = 0;
    static constexpr uint32_t _14Samplers = 1;
    static constexpr uint32_t _58Samplers = 2;
    static constexpr uint32_t _912Samplers = 3;
    static constexpr uint32_t _1316Samplers = 4;
    static constexpr uint32_t Dmask = 0;
    uint32_t DWordLength = 6;
    uint32_t _3DCommandSubOpcode = 27;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t PatchCountThreshold = 0;
    bool SoftwareExceptionEnable = false;
    bool IllegalOpcodeExceptionEnable = false;
    uint32_t FloatingPointMode = 0;
    uint32_t ThreadDispatchPriority = 0;
    uint32_t BindingTableEntryCount = 0;
    uint32_t SamplerCount = 0;
    uint32_t InstanceCount = 0;
    uint32_t MaximumNumberofThreads = 0;
    bool StatisticsEnable = false;
    bool Enable = false;
    uint64_t KernelStartPointer = 0;
    uint32_t ScratchSpaceBuffer = 0;
    bool IncludePrimitiveID = false;
    uint32_t VertexURBEntryReadOffset = 0;
    uint32_t VertexURBEntryReadLength = 0;
    uint32_t DispatchGRFStartRegisterForURBData = 0;
    bool IncludeVertexHandles = false;
    bool AccessesUAV = false;
    uint32_t VectorMaskEnable = 0;
    bool SingleProgramFlow = false;
    uint32_t DispatchGRFStartRegisterForURBData5 = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(PatchCountThreshold, 0, 3));
        dw[1] |= uint32_t(detail::u(SoftwareExceptionEnable, 12, 12));
        dw[1] |= uint32_t(detail::u(IllegalOpcodeExceptionEnable, 13, 13));
        dw[1] |= uint32_t(detail::u(FloatingPointMode, 16, 16));
        dw[1] |= uint32_t(detail::u(ThreadDispatchPriority, 17, 17));
        dw[1] |= uint32_t(detail::u(BindingTableEntryCount, 18, 25));
        dw[1] |= uint32_t(detail::u(SamplerCount, 27, 29));
        dw[2] |= uint32_t(detail::u(InstanceCount, 0, 4));
        dw[2] |= uint32_t(detail::u(MaximumNumberofThreads, 8, 16));
        dw[2] |= uint32_t(detail::u(StatisticsEnable, 29, 29));
        dw[2] |= uint32_t(detail::u(Enable, 31, 31));
        detail::put2(dw + 3, detail::a(KernelStartPointer, 6, 63));
        dw[5] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
        dw[7] |= uint32_t(detail::u(IncludePrimitiveID, 0, 0));
        dw[7] |= uint32_t(detail::u(VertexURBEntryReadOffset, 4, 9));
        dw[7] |= uint32_t(detail::u(VertexURBEntryReadLength, 11, 16));
        dw[7] |= uint32_t(detail::u(DispatchGRFStartRegisterForURBData, 19, 23));
        dw[7] |= uint32_t(detail::u(IncludeVertexHandles, 24, 24));
        dw[7] |= uint32_t(detail::u(AccessesUAV, 25, 25));
        dw[7] |= uint32_t(detail::u(VectorMaskEnable, 26, 26));
        dw[7] |= uint32_t(detail::u(SingleProgramFlow, 27, 27));
        dw[7] |= uint32_t(detail::u(DispatchGRFStartRegisterForURBData5, 28, 28));
    }
};

// instruction 3DSTATE_TE (xe2.xml)
struct T3DSTATE_TE {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t HW_TESS = 0;
    static constexpr uint32_t FORCE_MIN = 3;
    static constexpr uint32_t QUAD = 0;
    static constexpr uint32_t TRI = 1;
    static constexpr uint32_t ISOLINE = 2;
    static constexpr uint32_t OUTPUT_POINT = 0;
    static constexpr uint32_t OUTPUT_LINE = 1;
    static constexpr uint32_t OUTPUT_TRI_CW = 2;
    static constexpr uint32_t OUTPUT_TRI_CCW = 3;
    static constexpr uint32_t INTEGER = 0;
    static constexpr uint32_t ODD_FRACTIONAL = 1;
    static constexpr uint32_t EVEN_FRACTIONAL = 2;
    static constexpr uint32_t POW2 = 3;
    static constexpr uint32_t TEDMODE_OFF = 0;
    static constexpr uint32_t TEDMODE_RR_STRICT = 1;
    static constexpr uint32_t TEDMODE_RR_FREE = 2;
    static constexpr uint32_t TEDLEVEL_PATCH = 0;
    static constexpr uint32_t TEDLEVEL_REGION = 1;
    static constexpr uint32_t FLOAT32 = 0;
    static constexpr uint32_t FLOAT16 = 1;
    static constexpr uint32_t LEGACY = 0;
    static constexpr uint32_t REVERSED = 2;
    static constexpr uint32_t REVERSED_TRI_INSIDE_SEPARATE = 3;
    static constexpr uint32_t SPT_8_TRIANGLES = 0;
    static constexpr uint32_t SPT_16_TRIANGLES = 1;
    static constexpr uint32_t SPT_32_TRIANGLES = 2;
    static constexpr uint32_t SPT_64_TRIANGLES = 3;
    static constexpr uint32_t _64_TRIANGLES = 0;
    static constexpr uint32_t _96_TRIANGLES = 1;
    static constexpr uint32_t _128_TRIANGLES = 2;
    static constexpr uint32_t _192_TRIANGLES = 3;
    static constexpr uint32_t _256_TRIANGLES = 4;
    static constexpr uint32_t _384_TRIANGLES = 5;
    static constexpr uint32_t _512_TRIANGLES = 6;
    static constexpr uint32_t _768_TRIANGLES = 7;
    static constexpr uint32_t _1K_TRIANGLES = 8;
    static constexpr uint32_t _15K_TRIANGLES = 9;
    static constexpr uint32_t _2K_TRIANGLES = 10;
    static constexpr uint32_t _3K_TRIANGLES = 11;
    static constexpr uint32_t _4K_TRIANGLES = 12;
    static constexpr uint32_t _6K_TRIANGLES = 13;
    static constexpr uint32_t _8K_TRIANGLES = 14;
    static constexpr uint32_t _12K_TRIANGLES = 15;
    static constexpr uint32_t MULTIPLIER_0 = 0;
    static constexpr uint32_t MULTIPLIER_1 = 1;
    static constexpr uint32_t MULTIPLIER_2 = 2;
    static constexpr uint32_t MULTIPLIER_4 = 3;
    uint32_t DWordLength = 3;
    uint32_t _3DCommandSubOpcode = 28;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool TEEnable = false;
    uint32_t TEMode = 0;
    uint32_t TEDomain = 0;
    uint32_t OutputTopology = 0;
    uint32_t NumberOfRegionsPerPatch = 0;
    uint32_t Partitioning = 0;
    uint32_t TessellationDistributionMode = 0;
    uint32_t TessellationDistributionLevel = 0;
    bool TessellationScaleFactorEnable = false;
    uint32_t TessellationFactorFormat = 0;
    uint32_t PatchHeaderLayout = 0;
    uint32_t SmallPatchThreshold = 0;
    uint32_t TargetBlockSize = 0;
    uint32_t LocalBOPAccumulatorThreshold = 0;
    float MaximumTessellationFactorOdd = 0.0f;
    float MaximumTessellationFactorNotOdd = 0.0f;
    float TessellationScaleFactor = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(TEEnable, 0, 0));
        dw[1] |= uint32_t(detail::u(TEMode, 1, 2));
        dw[1] |= uint32_t(detail::u(TEDomain, 4, 5));
        dw[1] |= uint32_t(detail::u(OutputTopology, 8, 9));
        dw[1] |= uint32_t(detail::u(NumberOfRegionsPerPatch, 10, 11));
        dw[1] |= uint32_t(detail::u(Partitioning, 12, 13));
        dw[1] |= uint32_t(detail::u(TessellationDistributionMode, 14, 15));
        dw[1] |= uint32_t(detail::u(TessellationDistributionLevel, 17, 18));
        dw[1] |= uint32_t(detail::u(TessellationScaleFactorEnable, 19, 19));
        dw[1] |= uint32_t(detail::u(TessellationFactorFormat, 20, 20));
        dw[1] |= uint32_t(detail::u(PatchHeaderLayout, 22, 23));
        dw[1] |= uint32_t(detail::u(SmallPatchThreshold, 24, 25));
        dw[1] |= uint32_t(detail::u(TargetBlockSize, 26, 29));
        dw[1] |= uint32_t(detail::u(LocalBOPAccumulatorThreshold, 30, 31));
        dw[2] |= uint32_t(detail::f(MaximumTessellationFactorOdd, 0));
        dw[3] |= uint32_t(detail::f(MaximumTessellationFactorNotOdd, 0));
        dw[4] |= uint32_t(detail::f(TessellationScaleFactor, 0));
    }
};

// instruction 3DSTATE_DS (gen125.xml)
struct T3DSTATE_DS {
    static constexpr uint32_t kLength = 11;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t IEEE754 = 0;
    static constexpr uint32_t Alternate = 1;
    static constexpr uint32_t High = 1;
    static constexpr uint32_t NoSamplers = 0;
    static constexpr uint32_t _14Samplers = 1;
    static constexpr uint32_t _58Samplers = 2;
    static constexpr uint32_t _912Samplers = 3;
    static constexpr uint32_t _1316Samplers = 4;
    static constexpr uint32_t DISPATCH_MODE_SIMD8_SINGLE_PATCH = 1;
    static constexpr uint32_t DISPATCH_MODE_SIMD8_SINGLE_OR_DUAL_PATCH = 2;
    uint32_t DWordLength = 9;
    uint32_t _3DCommandSubOpcode = 29;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t KernelStartPointer = 0;
    bool SoftwareExceptionEnable = false;
    bool IllegalOpcodeExceptionEnable = false;
    bool AccessesUAV = false;
    uint32_t FloatingPointMode = 0;
    uint32_t ThreadDispatchPriority = 0;
    uint32_t BindingTableEntryCount = 0;
    uint32_t SamplerCount = 0;
    bool VectorMaskEnable = false;
    uint32_t ScratchSpaceBuffer = 0;
    uint32_t PatchURBEntryReadOffset = 0;
    uint32_t PatchURBEntryReadLength = 0;
    uint32_t DispatchGRFStartRegisterForURBData = 0;
    bool Enable = false;
    bool CacheDisable = false;
    bool ComputeWCoordinateEnable = false;
    uint32_t DispatchMode = 0;
    bool PrimitiveIDNotRequired = false;
    bool StatisticsEnable = false;
    uint32_t MaximumNumberofThreads = 0;
    uint32_t UserClipDistanceCullTestEnableBitmask = 0;
    uint32_t UserClipDistanceClipTestEnableBitmask = 0;
    uint32_t VertexURBEntryOutputLength = 0;
    uint32_t VertexURBEntryOutputReadOffset = 0;
    uint64_t DUAL_PATCHKernelStartPointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        detail::put2(dw + 1, detail::a(KernelStartPointer, 6, 63));
        dw[3] |= uint32_t(detail::u(SoftwareExceptionEnable, 7, 7));
        dw[3] |= uint32_t(detail::u(IllegalOpcodeExceptionEnable, 13, 13));
        dw[3] |= uint32_t(detail::u(AccessesUAV, 14, 14));
        dw[3] |= uint32_t(detail::u(FloatingPointMode, 16, 16));
        dw[3] |= uint32_t(detail::u(ThreadDispatchPriority, 17, 17));
        dw[3] |= uint32_t(detail::u(BindingTableEntryCount, 18, 25));
        dw[3] |= uint32_t(detail::u(SamplerCount, 27, 29));
        dw[3] |= uint32_t(detail::u(VectorMaskEnable, 30, 30));
        dw[4] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
        dw[6] |= uint32_t(detail::u(PatchURBEntryReadOffset, 4, 9));
        dw[6] |= uint32_t(detail::u(PatchURBEntryReadLength, 11, 17));
        dw[6] |= uint32_t(detail::u(DispatchGRFStartRegisterForURBData, 20, 24));
        dw[7] |= uint32_t(detail::u(Enable, 0, 0));
        dw[7] |= uint32_t(detail::u(CacheDisable, 1, 1));
        dw[7] |= uint32_t(detail::u(ComputeWCoordinateEnable, 2, 2));
        dw[7] |= uint32_t(detail::u(DispatchMode, 3, 4));
        dw[7] |= uint32_t(detail::u(PrimitiveIDNotRequired, 9, 9));
        dw[7] |= uint32_t(detail::u(StatisticsEnable, 10, 10));
        dw[7] |= uint32_t(detail::u(MaximumNumberofThreads, 21, 30));
        dw[8] |= uint32_t(detail::u(UserClipDistanceCullTestEnableBitmask, 0, 7));
        dw[8] |= uint32_t(detail::u(UserClipDistanceClipTestEnableBitmask, 8, 15));
        dw[8] |= uint32_t(detail::u(VertexURBEntryOutputLength, 16, 20));
        dw[8] |= uint32_t(detail::u(VertexURBEntryOutputReadOffset, 21, 26));
        detail::put2(dw + 9, detail::a(DUAL_PATCHKernelStartPointer, 6, 63));
    }
};

// instruction 3DSTATE_GS (xe2.xml)
struct T3DSTATE_GS {
    static constexpr uint32_t kLength = 10;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t IEEE754 = 0;
    static constexpr uint32_t Alternate = 1;
    static constexpr uint32_t Normal = 0;
    static constexpr uint32_t High = 1;
    static constexpr uint32_t NoSamplers = 0;
    static constexpr uint32_t _14Samplers = 1;
    static constexpr uint32_t _58Samplers = 2;
    static constexpr uint32_t _912Samplers = 3;
    static constexpr uint32_t _1316Samplers = 4;
    static constexpr uint32_t Dmask = 0;
    static constexpr uint32_t LEADING = 0;
    static constexpr uint32_t TRAILING = 1;
    static constexpr uint32_t CUT = 0;
    static constexpr uint32_t SID = 1;
    uint32_t DWordLength = 8;
    uint32_t _3DCommandSubOpcode = 17;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t KernelStartPointer = 0;
    uint32_t ExpectedVertexCount = 0;
    bool SoftwareExceptionEnable = false;
    bool MaskStackExceptionEnable = false;
    bool AccessesUAV = false;
    bool IllegalOpcodeExceptionEnable = false;
    uint32_t FloatingPointMode = 0;
    uint32_t ThreadDispatchPriority = 0;
    uint32_t BindingTableEntryCount = 0;
    uint32_t SamplerCount = 0;
    uint32_t VectorMaskEnable = 0;
    bool SingleProgramFlow = false;
    uint32_t ScratchSpaceBuffer = 0;
    uint32_t DispatchGRFStartRegisterForURBData = 0;
    uint32_t VertexURBEntryReadOffset = 0;
    bool IncludeVertexHandles = false;
    uint32_t VertexURBEntryReadLength = 0;
    uint32_t OutputTopology = 0;
    uint32_t OutputVertexSize = 0;
    uint32_t DispatchGRFStartRegisterForURBData54 = 0;
    bool Enable = false;
    bool DiscardAdjacency = false;
    uint32_t ReorderMode = 0;
    bool Hint = false;
    bool IncludePrimitiveID = false;
    uint32_t InvocationsIncrementValue = 0;
    bool StatisticsEnable = false;
    uint32_t DefaultStreamId = 0;
    uint32_t InstanceControl = 0;
    uint32_t ControlDataHeaderSize = 0;
    uint32_t MaximumNumberofThreads = 0;
    uint32_t StaticOutputVertexCount = 0;
    bool StaticOutput = false;
    uint32_t ControlDataFormat = 0;
    uint32_t UserClipDistanceCullTestEnableBitmask = 0;
    uint32_t UserClipDistanceClipTestEnableBitmask = 0;
    uint32_t VertexURBEntryOutputLength = 0;
    uint32_t VertexURBEntryOutputReadOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        detail::put2(dw + 1, detail::a(KernelStartPointer, 6, 63));
        dw[3] |= uint32_t(detail::u(ExpectedVertexCount, 0, 5));
        dw[3] |= uint32_t(detail::u(SoftwareExceptionEnable, 7, 7));
        dw[3] |= uint32_t(detail::u(MaskStackExceptionEnable, 11, 11));
        dw[3] |= uint32_t(detail::u(AccessesUAV, 12, 12));
        dw[3] |= uint32_t(detail::u(IllegalOpcodeExceptionEnable, 13, 13));
        dw[3] |= uint32_t(detail::u(FloatingPointMode, 16, 16));
        dw[3] |= uint32_t(detail::u(ThreadDispatchPriority, 17, 17));
        dw[3] |= uint32_t(detail::u(BindingTableEntryCount, 18, 25));
        dw[3] |= uint32_t(detail::u(SamplerCount, 27, 29));
        dw[3] |= uint32_t(detail::u(VectorMaskEnable, 30, 30));
        dw[3] |= uint32_t(detail::u(SingleProgramFlow, 31, 31));
        dw[4] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
        dw[6] |= uint32_t(detail::u(DispatchGRFStartRegisterForURBData, 0, 3));
        dw[6] |= uint32_t(detail::u(VertexURBEntryReadOffset, 4, 9));
        dw[6] |= uint32_t(detail::u(IncludeVertexHandles, 10, 10));
        dw[6] |= uint32_t(detail::u(VertexURBEntryReadLength, 11, 16));
        dw[6] |= uint32_t(detail::u(OutputTopology, 17, 22));
        dw[6] |= uint32_t(detail::u(OutputVertexSize, 23, 28));
        dw[6] |= uint32_t(detail::u(DispatchGRFStartRegisterForURBData54, 29, 30));
        dw[7] |= uint32_t(detail::u(Enable, 0, 0));
        dw[7] |= uint32_t(detail::u(DiscardAdjacency, 1, 1));
        dw[7] |= uint32_t(detail::u(ReorderMode, 2, 2));
        dw[7] |= uint32_t(detail::u(Hint, 3, 3));
        dw[7] |= uint32_t(detail::u(IncludePrimitiveID, 4, 4));
        dw[7] |= uint32_t(detail::u(InvocationsIncrementValue, 5, 9));
        dw[7] |= uint32_t(detail::u(StatisticsEnable, 10, 10));
        dw[7] |= uint32_t(detail::u(DefaultStreamId, 13, 14));
        dw[7] |= uint32_t(detail::u(InstanceControl, 15, 19));
        dw[7] |= uint32_t(detail::u(ControlDataHeaderSize, 20, 23));
        dw[8] |= uint32_t(detail::u(MaximumNumberofThreads, 0, 8));
        dw[8] |= uint32_t(detail::u(StaticOutputVertexCount, 16, 26));
        dw[8] |= uint32_t(detail::u(StaticOutput, 30, 30));
        dw[8] |= uint32_t(detail::u(ControlDataFormat, 31, 31));
        dw[9] |= uint32_t(detail::u(UserClipDistanceCullTestEnableBitmask, 0, 7));
        dw[9] |= uint32_t(detail::u(UserClipDistanceClipTestEnableBitmask, 8, 15));
        dw[9] |= uint32_t(detail::u(VertexURBEntryOutputLength, 16, 20));
        dw[9] |= uint32_t(detail::u(VertexURBEntryOutputReadOffset, 21, 26));
    }
};

// instruction 3DSTATE_STREAMOUT (gen80.xml)
struct T3DSTATE_STREAMOUT {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t Resreved = 1;
    static constexpr uint32_t Force_Off = 2;
    static constexpr uint32_t Force_on = 3;
    static constexpr uint32_t LEADING = 0;
    static constexpr uint32_t TRAILING = 1;
    uint32_t DWordLength = 3;
    uint32_t _3DCommandSubOpcode = 30;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ForceRendering = 0;
    bool SOStatisticsEnable = false;
    uint32_t ReorderMode = 0;
    uint32_t RenderStreamSelect = 0;
    bool RenderingDisable = false;
    bool SOFunctionEnable = false;
    uint32_t Stream0VertexReadLength = 0;
    uint32_t Stream0VertexReadOffset = 0;
    uint32_t Stream1VertexReadLength = 0;
    uint32_t Stream1VertexReadOffset = 0;
    uint32_t Stream2VertexReadLength = 0;
    uint32_t Stream2VertexReadOffset = 0;
    uint32_t Stream3VertexReadLength = 0;
    uint32_t Stream3VertexReadOffset = 0;
    uint32_t Buffer0SurfacePitch = 0;
    uint32_t Buffer1SurfacePitch = 0;
    uint32_t Buffer2SurfacePitch = 0;
    uint32_t Buffer3SurfacePitch = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ForceRendering, 23, 24));
        dw[1] |= uint32_t(detail::u(SOStatisticsEnable, 25, 25));
        dw[1] |= uint32_t(detail::u(ReorderMode, 26, 26));
        dw[1] |= uint32_t(detail::u(RenderStreamSelect, 27, 28));
        dw[1] |= uint32_t(detail::u(RenderingDisable, 30, 30));
        dw[1] |= uint32_t(detail::u(SOFunctionEnable, 31, 31));
        dw[2] |= uint32_t(detail::u(Stream0VertexReadLength, 0, 4));
        dw[2] |= uint32_t(detail::u(Stream0VertexReadOffset, 5, 5));
        dw[2] |= uint32_t(detail::u(Stream1VertexReadLength, 8, 12));
        dw[2] |= uint32_t(detail::u(Stream1VertexReadOffset, 13, 13));
        dw[2] |= uint32_t(detail::u(Stream2VertexReadLength, 16, 20));
        dw[2] |= uint32_t(detail::u(Stream2VertexReadOffset, 21, 21));
        dw[2] |= uint32_t(detail::u(Stream3VertexReadLength, 24, 28));
        dw[2] |= uint32_t(detail::u(Stream3VertexReadOffset, 29, 29));
        dw[3] |= uint32_t(detail::u(Buffer0SurfacePitch, 0, 11));
        dw[3] |= uint32_t(detail::u(Buffer1SurfacePitch, 16, 27));
        dw[4] |= uint32_t(detail::u(Buffer2SurfacePitch, 0, 11));
        dw[4] |= uint32_t(detail::u(Buffer3SurfacePitch, 16, 27));
    }
};

// instruction 3DSTATE_CLIP (xe2.xml)
struct T3DSTATE_CLIP {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t _8Bit = 0;
    static constexpr uint32_t _4Bit = 1;
    static constexpr uint32_t CLIPMODE_NORMAL = 0;
    static constexpr uint32_t CLIPMODE_REJECT_ALL = 3;
    static constexpr uint32_t CLIPMODE_ACCEPT_ALL = 4;
    static constexpr uint32_t APIMODE_OGL = 0;
    static constexpr uint32_t APIMODE_D3D = 1;
    uint32_t DWordLength = 2;
    uint32_t _3DCommandSubOpcode = 18;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t UserClipDistanceCullTestEnableBitmask = 0;
    bool StatisticsEnable = false;
    bool ForceClipMode = false;
    bool ForceUserClipDistanceClipTestEnableBitmask = false;
    bool EarlyCullEnable = false;
    uint32_t VertexSubPixelPrecisionSelect = 0;
    bool ForceUserClipDistanceCullTestEnableBitmask = false;
    uint32_t TriangleFanProvokingVertexSelect = 0;
    uint32_t LineStripListProvokingVertexSelect = 0;
    uint32_t TriangleStripListProvokingVertexSelect = 0;
    uint32_t TriangleStripOddProvokingVertexSelect = 0;
    bool NonPerspectiveBarycentricEnable = false;
    bool PerspectiveDivideDisable = false;
    uint32_t ClipMode = 0;
    uint32_t UserClipDistanceClipTestEnableBitmask = 0;
    bool GuardbandClipTestEnable = false;
    bool ViewportXYClipTestEnable = false;
    uint32_t APIMode = 0;
    bool ClipEnable = false;
    uint32_t MaximumVPIndex = 0;
    bool ForceZeroRTAIndexEnable = false;
    float MaximumPointWidth = 0.0f;
    float MinimumPointWidth = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(UserClipDistanceCullTestEnableBitmask, 0, 7));
        dw[1] |= uint32_t(detail::u(StatisticsEnable, 10, 10));
        dw[1] |= uint32_t(detail::u(ForceClipMode, 16, 16));
        dw[1] |= uint32_t(detail::u(ForceUserClipDistanceClipTestEnableBitmask, 17, 17));
        dw[1] |= uint32_t(detail::u(EarlyCullEnable, 18, 18));
        dw[1] |= uint32_t(detail::u(VertexSubPixelPrecisionSelect, 19, 19));
        dw[1] |= uint32_t(detail::u(ForceUserClipDistanceCullTestEnableBitmask, 20, 20));
        dw[2] |= uint32_t(detail::u(TriangleFanProvokingVertexSelect, 0, 1));
        dw[2] |= uint32_t(detail::u(LineStripListProvokingVertexSelect, 2, 3));
        dw[2] |= uint32_t(detail::u(TriangleStripListProvokingVertexSelect, 4, 5));
        dw[2] |= uint32_t(detail::u(TriangleStripOddProvokingVertexSelect, 6, 7));
        dw[2] |= uint32_t(detail::u(NonPerspectiveBarycentricEnable, 8, 8));
        dw[2] |= uint32_t(detail::u(PerspectiveDivideDisable, 9, 9));
        dw[2] |= uint32_t(detail::u(ClipMode, 13, 15));
        dw[2] |= uint32_t(detail::u(UserClipDistanceClipTestEnableBitmask, 16, 23));
        dw[2] |= uint32_t(detail::u(GuardbandClipTestEnable, 26, 26));
        dw[2] |= uint32_t(detail::u(ViewportXYClipTestEnable, 28, 28));
        dw[2] |= uint32_t(detail::u(APIMode, 30, 30));
        dw[2] |= uint32_t(detail::u(ClipEnable, 31, 31));
        dw[3] |= uint32_t(detail::u(MaximumVPIndex, 0, 3));
        dw[3] |= uint32_t(detail::u(ForceZeroRTAIndexEnable, 5, 5));
        dw[3] |= uint32_t(detail::uf(MaximumPointWidth, 6, 16, 3));
        dw[3] |= uint32_t(detail::uf(MinimumPointWidth, 17, 27, 3));
    }
};

// instruction 3DSTATE_SF (xe2.xml)
struct T3DSTATE_SF {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t _05pixels = 0;
    static constexpr uint32_t _10pixels = 1;
    static constexpr uint32_t _20pixels = 2;
    static constexpr uint32_t _40pixels = 3;
    static constexpr uint32_t BlockDerefSize32 = 0;
    static constexpr uint32_t PerPolyDerefMode = 1;
    static constexpr uint32_t BlockDerefSize8 = 2;
    static constexpr uint32_t MeshShaderEODB = 3;
    static constexpr uint32_t Vertex = 0;
    static constexpr uint32_t State = 1;
    static constexpr uint32_t _8Bit = 0;
    static constexpr uint32_t _4Bit = 1;
    static constexpr uint32_t AALINEDISTANCE_TRUE = 1;
    uint32_t DWordLength = 2;
    uint32_t _3DCommandSubOpcode = 19;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool ViewportTransformEnable = false;
    bool StatisticsEnable = false;
    bool LegacyGlobalDepthBiasEnable = false;
    float LineWidth = 0.0f;
    uint32_t LineEndCapAntialiasingRegionWidth = 0;
    uint32_t DerefBlockSize = 0;
    float PointWidth = 0.0f;
    uint32_t PointWidthSource = 0;
    uint32_t VertexSubPixelPrecisionSelect = 0;
    bool SmoothPointEnable = false;
    uint32_t AALineDistanceMode = 0;
    uint32_t TriangleStripOddProvokingVertexSelect = 0;
    uint32_t TriangleFanProvokingVertexSelect = 0;
    uint32_t LineStripListProvokingVertexSelect = 0;
    uint32_t TriangleStripListProvokingVertexSelect = 0;
    bool LastPixelEnable = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ViewportTransformEnable, 1, 1));
        dw[1] |= uint32_t(detail::u(StatisticsEnable, 10, 10));
        dw[1] |= uint32_t(detail::u(LegacyGlobalDepthBiasEnable, 11, 11));
        dw[1] |= uint32_t(detail::uf(LineWidth, 12, 29, 7));
        dw[2] |= uint32_t(detail::u(LineEndCapAntialiasingRegionWidth, 16, 17));
        dw[2] |= uint32_t(detail::u(DerefBlockSize, 29, 30));
        dw[3] |= uint32_t(detail::uf(PointWidth, 0, 10, 3));
        dw[3] |= uint32_t(detail::u(PointWidthSource, 11, 11));
        dw[3] |= uint32_t(detail::u(VertexSubPixelPrecisionSelect, 12, 12));
        dw[3] |= uint32_t(detail::u(SmoothPointEnable, 13, 13));
        dw[3] |= uint32_t(detail::u(AALineDistanceMode, 14, 14));
        dw[3] |= uint32_t(detail::u(TriangleStripOddProvokingVertexSelect, 23, 24));
        dw[3] |= uint32_t(detail::u(TriangleFanProvokingVertexSelect, 25, 26));
        dw[3] |= uint32_t(detail::u(LineStripListProvokingVertexSelect, 27, 28));
        dw[3] |= uint32_t(detail::u(TriangleStripListProvokingVertexSelect, 29, 30));
        dw[3] |= uint32_t(detail::u(LastPixelEnable, 31, 31));
    }
};

// instruction 3DSTATE_RASTER (xe2.xml)
struct T3DSTATE_RASTER {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t FILL_MODE_SOLID = 0;
    static constexpr uint32_t FILL_MODE_WIREFRAME = 1;
    static constexpr uint32_t FILL_MODE_POINT = 2;
    static constexpr uint32_t MSRASTMODE_OFF_PIXEL = 0;
    static constexpr uint32_t MSRASTMODE_OFF_PATTERN = 1;
    static constexpr uint32_t MSRASTMODE_ON_PIXEL = 2;
    static constexpr uint32_t MSRASTMODE_ON_PATTERN = 3;
    static constexpr uint32_t CULLMODE_BOTH = 0;
    static constexpr uint32_t CULLMODE_NONE = 1;
    static constexpr uint32_t CULLMODE_FRONT = 2;
    static constexpr uint32_t CULLMODE_BACK = 3;
    static constexpr uint32_t FSC_NUMRASTSAMPLES_0 = 0;
    static constexpr uint32_t FSC_NUMRASTSAMPLES_1 = 1;
    static constexpr uint32_t FSC_NUMRASTSAMPLES_2 = 2;
    static constexpr uint32_t FSC_NUMRASTSAMPLES_4 = 3;
    static constexpr uint32_t FSC_NUMRASTSAMPLES_8 = 4;
    static constexpr uint32_t FSC_NUMRASTSAMPLES_16 = 5;
    static constexpr uint32_t Clockwise = 0;
    static constexpr uint32_t CounterClockwise = 1;
    static constexpr uint32_t DX9OGL = 0;
    static constexpr uint32_t DX100 = 1;
    static constexpr uint32_t DX101 = 2;
    uint32_t DWordLength = 3;
    uint32_t _3DCommandSubOpcode = 80;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool ViewportZNearClipTestEnable = false;
    bool ScissorRectangleEnable = false;
    bool AntialiasingEnable = false;
    uint32_t BackFaceFillMode = 0;
    uint32_t FrontFaceFillMode = 0;
    bool GlobalDepthOffsetEnablePoint = false;
    bool GlobalDepthOffsetEnableWireframe = false;
    bool GlobalDepthOffsetEnableSolid = false;
    uint32_t DXMultisampleRasterizationMode = 0;
    bool DXMultisampleRasterizationEnable = false;
    bool SmoothPointEnable = false;
    uint32_t ForceMultisampling = 0;
    uint32_t CullMode = 0;
    uint32_t ForcedSampleCount = 0;
    uint32_t FrontWinding = 0;
    uint32_t APIMode = 0;
    bool ConservativeRasterizationEnable = false;
    bool ViewportZFarClipTestEnable = false;
    bool LegacyBaryAssignmentDisable = false;
    float GlobalDepthOffsetConstant = 0.0f;
    float GlobalDepthOffsetScale = 0.0f;
    float GlobalDepthOffsetClamp = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ViewportZNearClipTestEnable, 0, 0));
        dw[1] |= uint32_t(detail::u(ScissorRectangleEnable, 1, 1));
        dw[1] |= uint32_t(detail::u(AntialiasingEnable, 2, 2));
        dw[1] |= uint32_t(detail::u(BackFaceFillMode, 3, 4));
        dw[1] |= uint32_t(detail::u(FrontFaceFillMode, 5, 6));
        dw[1] |= uint32_t(detail::u(GlobalDepthOffsetEnablePoint, 7, 7));
        dw[1] |= uint32_t(detail::u(GlobalDepthOffsetEnableWireframe, 8, 8));
        dw[1] |= uint32_t(detail::u(GlobalDepthOffsetEnableSolid, 9, 9));
        dw[1] |= uint32_t(detail::u(DXMultisampleRasterizationMode, 10, 11));
        dw[1] |= uint32_t(detail::u(DXMultisampleRasterizationEnable, 12, 12));
        dw[1] |= uint32_t(detail::u(SmoothPointEnable, 13, 13));
        dw[1] |= uint32_t(detail::u(ForceMultisampling, 14, 14));
        dw[1] |= uint32_t(detail::u(CullMode, 16, 17));
        dw[1] |= uint32_t(detail::u(ForcedSampleCount, 18, 20));
        dw[1] |= uint32_t(detail::u(FrontWinding, 21, 21));
        dw[1] |= uint32_t(detail::u(APIMode, 22, 23));
        dw[1] |= uint32_t(detail::u(ConservativeRasterizationEnable, 24, 24));
        dw[1] |= uint32_t(detail::u(ViewportZFarClipTestEnable, 26, 26));
        dw[1] |= uint32_t(detail::u(LegacyBaryAssignmentDisable, 27, 27));
        dw[2] |= uint32_t(detail::f(GlobalDepthOffsetConstant, 0));
        dw[3] |= uint32_t(detail::f(GlobalDepthOffsetScale, 0));
        dw[4] |= uint32_t(detail::f(GlobalDepthOffsetClamp, 0));
    }
};

// instruction 3DSTATE_SBE (xe2.xml)
struct T3DSTATE_SBE {
    static constexpr uint32_t kLength = 6;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t UPPERLEFT = 0;
    static constexpr uint32_t LOWERLEFT = 1;
    static constexpr uint32_t ACTIVE_COMPONENT_DISABLED = 0;
    static constexpr uint32_t ACTIVE_COMPONENT_XY = 1;
    static constexpr uint32_t ACTIVE_COMPONENT_XYZ = 2;
    static constexpr uint32_t ACTIVE_COMPONENT_XYZW = 3;
    uint32_t DWordLength = 4;
    uint32_t _3DCommandSubOpcode = 31;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t PrimitiveIDOverrideAttributeSelect = 0;
    uint32_t VertexURBEntryReadOffset = 0;
    uint32_t VertexURBEntryReadLength = 0;
    bool PrimitiveIDOverrideComponentX = false;
    bool PrimitiveIDOverrideComponentY = false;
    bool PrimitiveIDOverrideComponentZ = false;
    bool PrimitiveIDOverrideComponentW = false;
    uint32_t PointSpriteTextureCoordinateOrigin = 0;
    bool AttributeSwizzleEnable = false;
    uint32_t NumberofSFOutputAttributes = 0;
    bool ForceVertexURBEntryReadOffset = false;
    bool ForceVertexURBEntryReadLength = false;
    bool VertexAttributesBypass = false;
    uint32_t PointSpriteTextureCoordinateEnable = 0;
    uint32_t ConstantInterpolationEnable = 0;
    uint32_t AttributeActiveComponentFormat[32]{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(PrimitiveIDOverrideAttributeSelect, 0, 4));
        dw[1] |= uint32_t(detail::u(VertexURBEntryReadOffset, 5, 10));
        dw[1] |= uint32_t(detail::u(VertexURBEntryReadLength, 11, 15));
        dw[1] |= uint32_t(detail::u(PrimitiveIDOverrideComponentX, 16, 16));
        dw[1] |= uint32_t(detail::u(PrimitiveIDOverrideComponentY, 17, 17));
        dw[1] |= uint32_t(detail::u(PrimitiveIDOverrideComponentZ, 18, 18));
        dw[1] |= uint32_t(detail::u(PrimitiveIDOverrideComponentW, 19, 19));
        dw[1] |= uint32_t(detail::u(PointSpriteTextureCoordinateOrigin, 20, 20));
        dw[1] |= uint32_t(detail::u(AttributeSwizzleEnable, 21, 21));
        dw[1] |= uint32_t(detail::u(NumberofSFOutputAttributes, 22, 27));
        dw[1] |= uint32_t(detail::u(ForceVertexURBEntryReadOffset, 28, 28));
        dw[1] |= uint32_t(detail::u(ForceVertexURBEntryReadLength, 29, 29));
        dw[1] |= uint32_t(detail::u(VertexAttributesBypass, 31, 31));
        dw[2] |= uint32_t(detail::u(PointSpriteTextureCoordinateEnable, 0, 31));
        dw[3] |= uint32_t(detail::u(ConstantInterpolationEnable, 0, 31));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[0], 0, 1));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[1], 2, 3));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[2], 4, 5));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[3], 6, 7));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[4], 8, 9));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[5], 10, 11));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[6], 12, 13));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[7], 14, 15));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[8], 16, 17));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[9], 18, 19));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[10], 20, 21));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[11], 22, 23));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[12], 24, 25));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[13], 26, 27));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[14], 28, 29));
        dw[4] |= uint32_t(detail::u(AttributeActiveComponentFormat[15], 30, 31));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[16], 0, 1));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[17], 2, 3));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[18], 4, 5));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[19], 6, 7));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[20], 8, 9));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[21], 10, 11));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[22], 12, 13));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[23], 14, 15));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[24], 16, 17));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[25], 18, 19));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[26], 20, 21));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[27], 22, 23));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[28], 24, 25));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[29], 26, 27));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[30], 28, 29));
        dw[5] |= uint32_t(detail::u(AttributeActiveComponentFormat[31], 30, 31));
    }
};

// struct SF_OUTPUT_ATTRIBUTE_DETAIL (gen60.xml)
struct SF_OUTPUT_ATTRIBUTE_DETAIL {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t INPUTATTR = 0;
    static constexpr uint32_t INPUTATTR_FACING = 1;
    static constexpr uint32_t INPUTATTR_W = 2;
    static constexpr uint32_t INPUTATTR_FACING_W = 3;
    static constexpr uint32_t CONST_0000 = 0;
    static constexpr uint32_t CONST_0001_FLOAT = 1;
    static constexpr uint32_t CONST_1111_FLOAT = 2;
    static constexpr uint32_t PRIM_ID = 3;
    uint32_t SourceAttribute = 0;
    uint32_t SwizzleSelect = 0;
    uint32_t ConstantSource = 0;
    uint32_t SwizzleControlMode = 0;
    bool ComponentOverrideX = false;
    bool ComponentOverrideY = false;
    bool ComponentOverrideZ = false;
    bool ComponentOverrideW = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(SourceAttribute, 0, 4));
        dw[0] |= uint32_t(detail::u(SwizzleSelect, 6, 7));
        dw[0] |= uint32_t(detail::u(ConstantSource, 9, 10));
        dw[0] |= uint32_t(detail::u(SwizzleControlMode, 11, 11));
        dw[0] |= uint32_t(detail::u(ComponentOverrideX, 12, 12));
        dw[0] |= uint32_t(detail::u(ComponentOverrideY, 13, 13));
        dw[0] |= uint32_t(detail::u(ComponentOverrideZ, 14, 14));
        dw[0] |= uint32_t(detail::u(ComponentOverrideW, 15, 15));
    }
};

// instruction 3DSTATE_SBE_SWIZ (gen80.xml)
struct T3DSTATE_SBE_SWIZ {
    static constexpr uint32_t kLength = 11;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 9;
    uint32_t _3DCommandSubOpcode = 81;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    SF_OUTPUT_ATTRIBUTE_DETAIL Attribute[16]{};
    uint32_t AttributeWrapShortestEnables[16]{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::st(Attribute[0], 0, 15));
        dw[1] |= uint32_t(detail::st(Attribute[1], 16, 31));
        dw[2] |= uint32_t(detail::st(Attribute[2], 0, 15));
        dw[2] |= uint32_t(detail::st(Attribute[3], 16, 31));
        dw[3] |= uint32_t(detail::st(Attribute[4], 0, 15));
        dw[3] |= uint32_t(detail::st(Attribute[5], 16, 31));
        dw[4] |= uint32_t(detail::st(Attribute[6], 0, 15));
        dw[4] |= uint32_t(detail::st(Attribute[7], 16, 31));
        dw[5] |= uint32_t(detail::st(Attribute[8], 0, 15));
        dw[5] |= uint32_t(detail::st(Attribute[9], 16, 31));
        dw[6] |= uint32_t(detail::st(Attribute[10], 0, 15));
        dw[6] |= uint32_t(detail::st(Attribute[11], 16, 31));
        dw[7] |= uint32_t(detail::st(Attribute[12], 0, 15));
        dw[7] |= uint32_t(detail::st(Attribute[13], 16, 31));
        dw[8] |= uint32_t(detail::st(Attribute[14], 0, 15));
        dw[8] |= uint32_t(detail::st(Attribute[15], 16, 31));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[0], 0, 3));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[1], 4, 7));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[2], 8, 11));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[3], 12, 15));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[4], 16, 19));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[5], 20, 23));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[6], 24, 27));
        dw[9] |= uint32_t(detail::u(AttributeWrapShortestEnables[7], 28, 31));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[8], 0, 3));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[9], 4, 7));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[10], 8, 11));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[11], 12, 15));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[12], 16, 19));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[13], 20, 23));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[14], 24, 27));
        dw[10] |= uint32_t(detail::u(AttributeWrapShortestEnables[15], 28, 31));
    }
};

// instruction 3DSTATE_WM (gen125.xml)
struct T3DSTATE_WM {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t ForceOff = 1;
    static constexpr uint32_t ForceON = 2;
    static constexpr uint32_t RASTRULE_UPPER_LEFT = 0;
    static constexpr uint32_t RASTRULE_UPPER_RIGHT = 1;
    static constexpr uint32_t _05pixels = 0;
    static constexpr uint32_t _10pixels = 1;
    static constexpr uint32_t _20pixels = 2;
    static constexpr uint32_t _40pixels = 3;
    static constexpr uint32_t BIM_PERSPECTIVE_PIXEL = 1;
    static constexpr uint32_t BIM_PERSPECTIVE_CENTROID = 2;
    static constexpr uint32_t BIM_PERSPECTIVE_SAMPLE = 4;
    static constexpr uint32_t BIM_LINEAR_PIXEL = 8;
    static constexpr uint32_t BIM_LINEAR_CENTROID = 16;
    static constexpr uint32_t BIM_LINEAR_SAMPLE = 32;
    static constexpr uint32_t INTERP_PIXEL = 0;
    static constexpr uint32_t INTERP_CENTROID = 2;
    static constexpr uint32_t INTERP_SAMPLE = 3;
    static constexpr uint32_t EDSC_NORMAL = 0;
    static constexpr uint32_t EDSC_PSEXEC = 1;
    static constexpr uint32_t EDSC_PREPS = 2;
    static constexpr uint32_t SnakeWalk = 0;
    static constexpr uint32_t ZWalk = 1;
    static constexpr uint32_t _16x16granularity = 0;
    static constexpr uint32_t _32x32granularity = 1;
    static constexpr uint32_t _64x64granularity = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 20;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ForceKillPixelEnable = 0;
    uint32_t PointRasterizationRule = 0;
    bool LineStippleEnable = false;
    bool PolygonStippleEnable = false;
    uint32_t LineAntialiasingRegionWidth = 0;
    uint32_t LineEndCapAntialiasingRegionWidth = 0;
    uint32_t BarycentricInterpolationMode = 0;
    uint32_t PositionZWInterpolationMode = 0;
    uint32_t ForceThreadDispatchEnable = 0;
    uint32_t EarlyDepthStencilControl = 0;
    uint32_t WalkerDirection = 0;
    uint32_t WalkingGranularity = 2;
    bool LegacyDiamondLineRasterization = false;
    bool LegacyHierarchicalDepthBufferResolveEnable = false;
    bool LegacyDepthBufferResolveEnable = false;
    bool LegacyDepthBufferClearEnable = false;
    bool StatisticsEnable = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ForceKillPixelEnable, 0, 1));
        dw[1] |= uint32_t(detail::u(PointRasterizationRule, 2, 2));
        dw[1] |= uint32_t(detail::u(LineStippleEnable, 3, 3));
        dw[1] |= uint32_t(detail::u(PolygonStippleEnable, 4, 4));
        dw[1] |= uint32_t(detail::u(LineAntialiasingRegionWidth, 6, 7));
        dw[1] |= uint32_t(detail::u(LineEndCapAntialiasingRegionWidth, 8, 9));
        dw[1] |= uint32_t(detail::u(BarycentricInterpolationMode, 11, 16));
        dw[1] |= uint32_t(detail::u(PositionZWInterpolationMode, 17, 18));
        dw[1] |= uint32_t(detail::u(ForceThreadDispatchEnable, 19, 20));
        dw[1] |= uint32_t(detail::u(EarlyDepthStencilControl, 21, 22));
        dw[1] |= uint32_t(detail::u(WalkerDirection, 23, 23));
        dw[1] |= uint32_t(detail::u(WalkingGranularity, 24, 25));
        dw[1] |= uint32_t(detail::u(LegacyDiamondLineRasterization, 26, 26));
        dw[1] |= uint32_t(detail::u(LegacyHierarchicalDepthBufferResolveEnable, 27, 27));
        dw[1] |= uint32_t(detail::u(LegacyDepthBufferResolveEnable, 28, 28));
        dw[1] |= uint32_t(detail::u(LegacyDepthBufferClearEnable, 30, 30));
        dw[1] |= uint32_t(detail::u(StatisticsEnable, 31, 31));
    }
};

// instruction 3DSTATE_WM_HZ_OP (xe2.xml)
struct T3DSTATE_WM_HZ_OP {
    static constexpr uint32_t kLength = 6;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t SAMPLES_1 = 0;
    static constexpr uint32_t SAMPLES_2 = 1;
    static constexpr uint32_t SAMPLES_4 = 2;
    static constexpr uint32_t SAMPLES_8 = 3;
    static constexpr uint32_t SAMPLES_16 = 4;
    uint32_t DWordLength = 4;
    bool PredicateEnable = false;
    uint32_t _3DCommandSubOpcode = 82;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool DepthBufferPartialResolveEnable = false;
    uint32_t NumberofMultisamples = 0;
    uint32_t StencilClearValue = 0;
    bool StencilBufferResolveEnable = false;
    bool FullSurfaceDepthandStencilClear = false;
    bool PixelPositionOffsetEnable = false;
    bool HierarchicalDepthBufferResolveEnable = false;
    bool DepthBufferResolveEnable = false;
    bool ScissorRectangleEnable = false;
    bool DepthBufferClearEnable = false;
    bool StencilBufferClearEnable = false;
    uint32_t ClearRectangleXMin = 0;
    uint32_t ClearRectangleYMin = 0;
    uint32_t ClearRectangleXMax = 0;
    uint32_t ClearRectangleYMax = 0;
    uint32_t SampleMask = 0;
    float DepthClearValue = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(PredicateEnable, 8, 8));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DepthBufferPartialResolveEnable, 9, 9));
        dw[1] |= uint32_t(detail::u(NumberofMultisamples, 13, 15));
        dw[1] |= uint32_t(detail::u(StencilClearValue, 16, 23));
        dw[1] |= uint32_t(detail::u(StencilBufferResolveEnable, 24, 24));
        dw[1] |= uint32_t(detail::u(FullSurfaceDepthandStencilClear, 25, 25));
        dw[1] |= uint32_t(detail::u(PixelPositionOffsetEnable, 26, 26));
        dw[1] |= uint32_t(detail::u(HierarchicalDepthBufferResolveEnable, 27, 27));
        dw[1] |= uint32_t(detail::u(DepthBufferResolveEnable, 28, 28));
        dw[1] |= uint32_t(detail::u(ScissorRectangleEnable, 29, 29));
        dw[1] |= uint32_t(detail::u(DepthBufferClearEnable, 30, 30));
        dw[1] |= uint32_t(detail::u(StencilBufferClearEnable, 31, 31));
        dw[2] |= uint32_t(detail::u(ClearRectangleXMin, 0, 15));
        dw[2] |= uint32_t(detail::u(ClearRectangleYMin, 16, 31));
        dw[3] |= uint32_t(detail::u(ClearRectangleXMax, 0, 15));
        dw[3] |= uint32_t(detail::u(ClearRectangleYMax, 16, 31));
        dw[4] |= uint32_t(detail::u(SampleMask, 0, 15));
        dw[5] |= uint32_t(detail::f(DepthClearValue, 0));
    }
};

// instruction 3DSTATE_PS (xe2.xml)
struct T3DSTATE_PS {
    static constexpr uint32_t kLength = 12;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t PS_SIMD16 = 0;
    static constexpr uint32_t PS_SIMD32 = 1;
    static constexpr uint32_t RTNE = 0;
    static constexpr uint32_t RU = 1;
    static constexpr uint32_t RD = 2;
    static constexpr uint32_t RTZ = 3;
    static constexpr uint32_t IEEE754 = 0;
    static constexpr uint32_t Alternate = 1;
    static constexpr uint32_t Normal = 0;
    static constexpr uint32_t High = 1;
    static constexpr uint32_t FlushedtoZero = 0;
    static constexpr uint32_t Retained = 1;
    static constexpr uint32_t NoSamplers = 0;
    static constexpr uint32_t _14Samplers = 1;
    static constexpr uint32_t _58Samplers = 2;
    static constexpr uint32_t _912Samplers = 3;
    static constexpr uint32_t _1316Samplers = 4;
    static constexpr uint32_t Dmask = 0;
    static constexpr uint32_t Vmask = 1;
    static constexpr uint32_t Multiple = 0;
    static constexpr uint32_t Single = 1;
    static constexpr uint32_t POSOFFSET_NONE = 0;
    static constexpr uint32_t POSOFFSET_CENTROID = 2;
    static constexpr uint32_t POSOFFSET_SAMPLE = 3;
    static constexpr uint32_t RESOLVE_DISABLED = 0;
    static constexpr uint32_t _2x2 = 0;
    static constexpr uint32_t _4x2 = 1;
    static constexpr uint32_t POLY_PACK4_DYNAMIC = 0;
    static constexpr uint32_t POLY_PACK8_DYNAMIC = 1;
    static constexpr uint32_t POLY_PACK16_DYNAMIC = 2;
    static constexpr uint32_t POLY_PACK16_FIXED = 3;
    static constexpr uint32_t POLY_PACK8_FIXED = 4;
    static constexpr uint32_t PRI_SIMD = 0;
    static constexpr uint32_t PRI_POLY = 1;
    uint32_t DWordLength = 10;
    uint32_t _3DCommandSubOpcode = 32;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool Kernel0Enable = false;
    uint32_t Kernel0SIMDWidth = 0;
    uint64_t KernelStartPointer0 = 0;
    bool SoftwareExceptionEnable = false;
    bool MaskStackExceptionEnable = false;
    bool IllegalOpcodeExceptionEnable = false;
    uint32_t RoundingMode = 0;
    uint32_t FloatingPointMode = 0;
    uint32_t ThreadDispatchPriority = 0;
    uint32_t BindingTableEntryCount = 0;
    uint32_t SinglePrecisionDenormalMode = 0;
    uint32_t SamplerCount = 0;
    uint32_t VectorMaskEnable = 0;
    uint32_t SingleProgramFlow = 0;
    uint32_t ScratchSpaceBuffer = 0;
    uint32_t PositionXYOffsetSelect = 0;
    uint32_t RenderTargetResolveType = 0;
    bool RenderTargetFastClearEnable = false;
    bool OverlappingSubspansEnable = false;
    uint32_t _3DScoreboardAddressSizeselect = 0;
    uint32_t ClearResolveBTIforRenderTarget = 0;
    bool PixelScoreboardDisable = false;
    uint32_t MaximumNumberofThreadsPerPSD = 0;
    uint32_t DispatchGRFStartRegisterForConstantSetupData1 = 0;
    uint32_t DispatchGRFStartRegisterForConstantSetupData0 = 0;
    uint32_t Kernel0PolyPackingPolicy = 0;
    uint32_t Kernel0MaximumPolysperThread = 0;
    uint32_t Kernel1SelectionPriority = 0;
    bool Kernel1Enable = false;
    uint32_t Kernel1SIMDWidth = 0;
    uint64_t KernelStartPointer1 = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(Kernel0Enable, 0, 0));
        dw[1] |= uint32_t(detail::u(Kernel0SIMDWidth, 1, 1));
        detail::put2(dw + 1, detail::a(KernelStartPointer0, 6, 63));
        dw[3] |= uint32_t(detail::u(SoftwareExceptionEnable, 7, 7));
        dw[3] |= uint32_t(detail::u(MaskStackExceptionEnable, 11, 11));
        dw[3] |= uint32_t(detail::u(IllegalOpcodeExceptionEnable, 13, 13));
        dw[3] |= uint32_t(detail::u(RoundingMode, 14, 15));
        dw[3] |= uint32_t(detail::u(FloatingPointMode, 16, 16));
        dw[3] |= uint32_t(detail::u(ThreadDispatchPriority, 17, 17));
        dw[3] |= uint32_t(detail::u(BindingTableEntryCount, 18, 25));
        dw[3] |= uint32_t(detail::u(SinglePrecisionDenormalMode, 26, 26));
        dw[3] |= uint32_t(detail::u(SamplerCount, 27, 29));
        dw[3] |= uint32_t(detail::u(VectorMaskEnable, 30, 30));
        dw[3] |= uint32_t(detail::u(SingleProgramFlow, 31, 31));
        dw[4] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
        dw[6] |= uint32_t(detail::u(PositionXYOffsetSelect, 3, 4));
        dw[6] |= uint32_t(detail::u(RenderTargetResolveType, 6, 7));
        dw[6] |= uint32_t(detail::u(RenderTargetFastClearEnable, 8, 8));
        dw[6] |= uint32_t(detail::u(OverlappingSubspansEnable, 9, 9));
        dw[6] |= uint32_t(detail::u(_3DScoreboardAddressSizeselect, 10, 10));
        dw[6] |= uint32_t(detail::u(ClearResolveBTIforRenderTarget, 12, 19));
        dw[6] |= uint32_t(detail::u(PixelScoreboardDisable, 21, 21));
        dw[6] |= uint32_t(detail::u(MaximumNumberofThreadsPerPSD, 23, 31));
        dw[7] |= uint32_t(detail::u(DispatchGRFStartRegisterForConstantSetupData1, 8, 15));
        dw[7] |= uint32_t(detail::u(DispatchGRFStartRegisterForConstantSetupData0, 16, 23));
        dw[7] |= uint32_t(detail::u(Kernel0PolyPackingPolicy, 24, 26));
        dw[7] |= uint32_t(detail::u(Kernel0MaximumPolysperThread, 27, 29));
        dw[7] |= uint32_t(detail::u(Kernel1SelectionPriority, 31, 31));
        dw[8] |= uint32_t(detail::u(Kernel1Enable, 0, 0));
        dw[8] |= uint32_t(detail::u(Kernel1SIMDWidth, 1, 1));
        detail::put2(dw + 8, detail::a(KernelStartPointer1, 6, 63));
    }
};

// instruction 3DSTATE_PS_EXTRA (xe2.xml)
struct T3DSTATE_PS_EXTRA {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t ICMS_NONE = 0;
    static constexpr uint32_t ICMS_NORMAL = 1;
    static constexpr uint32_t ICMS_INNER_CONSERVATIVE = 2;
    static constexpr uint32_t ICMS_DEPTH_COVERAGE = 3;
    static constexpr uint32_t PSCDEPTH_OFF = 0;
    static constexpr uint32_t PSCDEPTH_ON = 1;
    static constexpr uint32_t PSCDEPTH_ON_GE = 2;
    static constexpr uint32_t PSCDEPTH_ON_LE = 3;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 79;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t InputCoverageMaskState = 0;
    bool PixelShaderHasUAV = false;
    bool PixelShaderIsPerCoarsePixel = false;
    bool PixelShaderComputesStencil = false;
    bool PixelShaderIsPerSample = false;
    bool PixelShaderDisablesAlphaToCoverage = false;
    bool SimplePSHint = false;
    bool PixelShaderRequiresCentroidOffsets = false;
    bool EnablePSDependencyOnCPsizeChange = false;
    bool PixelShaderRequiresSubpixelSampleOffsets = false;
    bool PixelShaderRequiresNonPerspectiveBaryPlaneCoefficients = false;
    bool PixelShaderRequiresPerspectiveBaryPlaneCoefficients = false;
    bool PixelShaderRequiresSourceDepthandorWPlaneCoefficients = false;
    bool PixelShaderRequiresRequestedCoarsePixelShadingSize = false;
    bool PixelShaderUsesSourceW = false;
    bool PixelShaderUsesSourceDepth = false;
    bool ForceComputedDepth = false;
    uint32_t PixelShaderComputedDepthMode = 0;
    bool PixelShaderKillsPixel = false;
    bool oMaskPresenttoRenderTarget = false;
    bool PixelShaderValid = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(InputCoverageMaskState, 0, 1));
        dw[1] |= uint32_t(detail::u(PixelShaderHasUAV, 2, 2));
        dw[1] |= uint32_t(detail::u(PixelShaderIsPerCoarsePixel, 4, 4));
        dw[1] |= uint32_t(detail::u(PixelShaderComputesStencil, 5, 5));
        dw[1] |= uint32_t(detail::u(PixelShaderIsPerSample, 6, 6));
        dw[1] |= uint32_t(detail::u(PixelShaderDisablesAlphaToCoverage, 7, 7));
        dw[1] |= uint32_t(detail::u(SimplePSHint, 9, 9));
        dw[1] |= uint32_t(detail::u(PixelShaderRequiresCentroidOffsets, 16, 16));
        dw[1] |= uint32_t(detail::u(EnablePSDependencyOnCPsizeChange, 17, 17));
        dw[1] |= uint32_t(detail::u(PixelShaderRequiresSubpixelSampleOffsets, 18, 18));
        dw[1] |= uint32_t(detail::u(PixelShaderRequiresNonPerspectiveBaryPlaneCoefficients, 19, 19));
        dw[1] |= uint32_t(detail::u(PixelShaderRequiresPerspectiveBaryPlaneCoefficients, 20, 20));
        dw[1] |= uint32_t(detail::u(PixelShaderRequiresSourceDepthandorWPlaneCoefficients, 21, 21));
        dw[1] |= uint32_t(detail::u(PixelShaderRequiresRequestedCoarsePixelShadingSize, 22, 22));
        dw[1] |= uint32_t(detail::u(PixelShaderUsesSourceW, 23, 23));
        dw[1] |= uint32_t(detail::u(PixelShaderUsesSourceDepth, 24, 24));
        dw[1] |= uint32_t(detail::u(ForceComputedDepth, 25, 25));
        dw[1] |= uint32_t(detail::u(PixelShaderComputedDepthMode, 26, 27));
        dw[1] |= uint32_t(detail::u(PixelShaderKillsPixel, 28, 28));
        dw[1] |= uint32_t(detail::u(oMaskPresenttoRenderTarget, 29, 29));
        dw[1] |= uint32_t(detail::u(PixelShaderValid, 31, 31));
    }
};

// instruction 3DSTATE_PS_BLEND (gen90.xml)
struct T3DSTATE_PS_BLEND {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 77;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool IndependentAlphaBlendEnable = false;
    bool AlphaTestEnable = false;
    uint32_t DestinationBlendFactor = 0;
    uint32_t SourceBlendFactor = 0;
    uint32_t DestinationAlphaBlendFactor = 0;
    uint32_t SourceAlphaBlendFactor = 0;
    bool ColorBufferBlendEnable = false;
    bool HasWriteableRT = false;
    bool AlphaToCoverageEnable = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(IndependentAlphaBlendEnable, 7, 7));
        dw[1] |= uint32_t(detail::u(AlphaTestEnable, 8, 8));
        dw[1] |= uint32_t(detail::u(DestinationBlendFactor, 9, 13));
        dw[1] |= uint32_t(detail::u(SourceBlendFactor, 14, 18));
        dw[1] |= uint32_t(detail::u(DestinationAlphaBlendFactor, 19, 23));
        dw[1] |= uint32_t(detail::u(SourceAlphaBlendFactor, 24, 28));
        dw[1] |= uint32_t(detail::u(ColorBufferBlendEnable, 29, 29));
        dw[1] |= uint32_t(detail::u(HasWriteableRT, 30, 30));
        dw[1] |= uint32_t(detail::u(AlphaToCoverageEnable, 31, 31));
    }
};

// instruction 3DSTATE_BLEND_STATE_POINTERS (gen80.xml)
struct T3DSTATE_BLEND_STATE_POINTERS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 36;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool BlendStatePointerValid = false;
    uint64_t BlendStatePointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(BlendStatePointerValid, 0, 0));
        dw[1] |= uint32_t(detail::a(BlendStatePointer, 6, 31));
    }
};

// instruction 3DSTATE_CC_STATE_POINTERS (gen80.xml)
struct T3DSTATE_CC_STATE_POINTERS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 14;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool ColorCalcStatePointerValid = false;
    uint64_t ColorCalcStatePointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ColorCalcStatePointerValid, 0, 0));
        dw[1] |= uint32_t(detail::a(ColorCalcStatePointer, 6, 31));
    }
};

// instruction 3DSTATE_WM_DEPTH_STENCIL (gen120.xml)
struct T3DSTATE_WM_DEPTH_STENCIL {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 2;
    bool StencilReferenceValueModifyDisable = false;
    bool StencilTestMaskModifyDisable = false;
    bool StencilWriteMaskModifyDisable = false;
    bool StencilStateModifyDisable = false;
    bool DepthStateModifyDisable = false;
    uint32_t _3DCommandSubOpcode = 78;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool DepthBufferWriteEnable = false;
    bool DepthTestEnable = false;
    bool StencilBufferWriteEnable = false;
    bool StencilTestEnable = false;
    bool DoubleSidedStencilEnable = false;
    uint32_t DepthTestFunction = 0;
    uint32_t StencilTestFunction = 0;
    uint32_t BackfaceStencilPassDepthPassOp = 0;
    uint32_t BackfaceStencilPassDepthFailOp = 0;
    uint32_t BackfaceStencilFailOp = 0;
    uint32_t BackfaceStencilTestFunction = 0;
    uint32_t StencilPassDepthPassOp = 0;
    uint32_t StencilPassDepthFailOp = 0;
    uint32_t StencilFailOp = 0;
    uint32_t BackfaceStencilWriteMask = 0;
    uint32_t BackfaceStencilTestMask = 0;
    uint32_t StencilWriteMask = 0;
    uint32_t StencilTestMask = 0;
    uint32_t BackfaceStencilReferenceValue = 0;
    uint32_t StencilReferenceValue = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(StencilReferenceValueModifyDisable, 8, 8));
        dw[0] |= uint32_t(detail::u(StencilTestMaskModifyDisable, 9, 9));
        dw[0] |= uint32_t(detail::u(StencilWriteMaskModifyDisable, 10, 10));
        dw[0] |= uint32_t(detail::u(StencilStateModifyDisable, 11, 11));
        dw[0] |= uint32_t(detail::u(DepthStateModifyDisable, 12, 12));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DepthBufferWriteEnable, 0, 0));
        dw[1] |= uint32_t(detail::u(DepthTestEnable, 1, 1));
        dw[1] |= uint32_t(detail::u(StencilBufferWriteEnable, 2, 2));
        dw[1] |= uint32_t(detail::u(StencilTestEnable, 3, 3));
        dw[1] |= uint32_t(detail::u(DoubleSidedStencilEnable, 4, 4));
        dw[1] |= uint32_t(detail::u(DepthTestFunction, 5, 7));
        dw[1] |= uint32_t(detail::u(StencilTestFunction, 8, 10));
        dw[1] |= uint32_t(detail::u(BackfaceStencilPassDepthPassOp, 11, 13));
        dw[1] |= uint32_t(detail::u(BackfaceStencilPassDepthFailOp, 14, 16));
        dw[1] |= uint32_t(detail::u(BackfaceStencilFailOp, 17, 19));
        dw[1] |= uint32_t(detail::u(BackfaceStencilTestFunction, 20, 22));
        dw[1] |= uint32_t(detail::u(StencilPassDepthPassOp, 23, 25));
        dw[1] |= uint32_t(detail::u(StencilPassDepthFailOp, 26, 28));
        dw[1] |= uint32_t(detail::u(StencilFailOp, 29, 31));
        dw[2] |= uint32_t(detail::u(BackfaceStencilWriteMask, 0, 7));
        dw[2] |= uint32_t(detail::u(BackfaceStencilTestMask, 8, 15));
        dw[2] |= uint32_t(detail::u(StencilWriteMask, 16, 23));
        dw[2] |= uint32_t(detail::u(StencilTestMask, 24, 31));
        dw[3] |= uint32_t(detail::u(BackfaceStencilReferenceValue, 0, 7));
        dw[3] |= uint32_t(detail::u(StencilReferenceValue, 8, 15));
    }
};

// instruction 3DSTATE_DEPTH_BUFFER (xe2.xml)
struct T3DSTATE_DEPTH_BUFFER {
    static constexpr uint32_t kLength = 8;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t D32_FLOAT = 1;
    static constexpr uint32_t D24_UNORM_X8_UINT = 3;
    static constexpr uint32_t D16_UNORM = 5;
    static constexpr uint32_t SURFTYPE_2D = 1;
    static constexpr uint32_t SURFTYPE_CUBE = 3;
    static constexpr uint32_t SURFTYPE_NULL = 7;
    static constexpr uint32_t TILE64 = 1;
    static constexpr uint32_t TILE4 = 3;
    uint32_t DWordLength = 6;
    uint32_t _3DCommandSubOpcode = 5;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t SurfacePitch = 0;
    bool HierarchicalDepthBufferEnable = false;
    bool CornerTexelMode = false;
    uint32_t SurfaceFormat = 0;
    bool NullPageCoherencyEnable = false;
    bool DepthWriteEnable = false;
    uint32_t SurfaceType = 0;
    uint64_t SurfaceBaseAddress = 0;
    uint32_t Width = 0;
    uint32_t Height = 0;
    uint32_t MOCS = 0;
    uint32_t MinimumArrayElement = 0;
    uint32_t Depth = 0;
    uint32_t RenderCompressionFormat = 0;
    uint32_t MipTailStartLOD = 0;
    uint32_t TiledMode = 0;
    uint32_t SurfaceQPitch = 0;
    uint32_t LOD = 0;
    uint32_t RenderTargetViewExtent = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(SurfacePitch, 0, 17));
        dw[1] |= uint32_t(detail::u(HierarchicalDepthBufferEnable, 22, 22));
        dw[1] |= uint32_t(detail::u(CornerTexelMode, 23, 23));
        dw[1] |= uint32_t(detail::u(SurfaceFormat, 24, 26));
        dw[1] |= uint32_t(detail::u(NullPageCoherencyEnable, 27, 27));
        dw[1] |= uint32_t(detail::u(DepthWriteEnable, 28, 28));
        dw[1] |= uint32_t(detail::u(SurfaceType, 29, 31));
        detail::put2(dw + 2, detail::a(SurfaceBaseAddress, 0, 63));
        dw[4] |= uint32_t(detail::u(Width, 1, 14));
        dw[4] |= uint32_t(detail::u(Height, 17, 30));
        dw[5] |= uint32_t(detail::u(MOCS, 0, 6));
        dw[5] |= uint32_t(detail::u(MinimumArrayElement, 8, 18));
        dw[5] |= uint32_t(detail::u(Depth, 20, 30));
        dw[6] |= uint32_t(detail::u(RenderCompressionFormat, 0, 3));
        dw[6] |= uint32_t(detail::u(MipTailStartLOD, 26, 29));
        dw[6] |= uint32_t(detail::u(TiledMode, 30, 31));
        dw[7] |= uint32_t(detail::u(SurfaceQPitch, 0, 14));
        dw[7] |= uint32_t(detail::u(LOD, 16, 19));
        dw[7] |= uint32_t(detail::u(RenderTargetViewExtent, 21, 31));
    }
};

// instruction 3DSTATE_STENCIL_BUFFER (xe2.xml)
struct T3DSTATE_STENCIL_BUFFER {
    static constexpr uint32_t kLength = 8;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t SURFTYPE_2D = 1;
    static constexpr uint32_t SURFTYPE_CUBE = 3;
    static constexpr uint32_t SURFTYPE_NULL = 7;
    static constexpr uint32_t TILE64 = 1;
    static constexpr uint32_t TILE4 = 3;
    uint32_t DWordLength = 6;
    uint32_t _3DCommandSubOpcode = 6;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t SurfacePitch = 0;
    bool CornerTexelMode = false;
    bool NullPageCoherencyEnable = false;
    bool StencilWriteEnable = false;
    uint32_t SurfaceType = 0;
    uint64_t SurfaceBaseAddress = 0;
    uint32_t Width = 0;
    uint32_t Height = 0;
    uint32_t MOCS = 0;
    uint32_t MinimumArrayElement = 0;
    uint32_t Depth = 0;
    uint32_t CompressionFormat = 0;
    uint32_t MipTailStartLOD = 0;
    uint32_t TiledMode = 0;
    uint32_t SurfaceQPitch = 0;
    uint32_t SurfLOD = 0;
    uint32_t RenderTargetViewExtent = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(SurfacePitch, 0, 16));
        dw[1] |= uint32_t(detail::u(CornerTexelMode, 23, 23));
        dw[1] |= uint32_t(detail::u(NullPageCoherencyEnable, 27, 27));
        dw[1] |= uint32_t(detail::u(StencilWriteEnable, 28, 28));
        dw[1] |= uint32_t(detail::u(SurfaceType, 29, 31));
        detail::put2(dw + 2, detail::a(SurfaceBaseAddress, 0, 63));
        dw[4] |= uint32_t(detail::u(Width, 1, 14));
        dw[4] |= uint32_t(detail::u(Height, 17, 30));
        dw[5] |= uint32_t(detail::u(MOCS, 0, 6));
        dw[5] |= uint32_t(detail::u(MinimumArrayElement, 8, 18));
        dw[5] |= uint32_t(detail::u(Depth, 20, 30));
        dw[6] |= uint32_t(detail::u(CompressionFormat, 0, 3));
        dw[6] |= uint32_t(detail::u(MipTailStartLOD, 26, 29));
        dw[6] |= uint32_t(detail::u(TiledMode, 30, 31));
        dw[7] |= uint32_t(detail::u(SurfaceQPitch, 0, 14));
        dw[7] |= uint32_t(detail::u(SurfLOD, 16, 19));
        dw[7] |= uint32_t(detail::u(RenderTargetViewExtent, 21, 31));
    }
};

// instruction 3DSTATE_HIER_DEPTH_BUFFER (gen125.xml)
struct T3DSTATE_HIER_DEPTH_BUFFER {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t TILE64 = 1;
    static constexpr uint32_t TILE4 = 3;
    uint32_t DWordLength = 3;
    uint32_t _3DCommandSubOpcode = 7;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t SurfacePitch = 0;
    bool HierarchicalDepthBufferWriteThruEnable = false;
    uint32_t TiledMode = 0;
    uint32_t MOCS = 0;
    uint64_t SurfaceBaseAddress = 0;
    uint32_t SurfaceQPitch = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(SurfacePitch, 0, 16));
        dw[1] |= uint32_t(detail::u(HierarchicalDepthBufferWriteThruEnable, 20, 20));
        dw[1] |= uint32_t(detail::u(TiledMode, 22, 23));
        dw[1] |= uint32_t(detail::u(MOCS, 25, 31));
        detail::put2(dw + 2, detail::a(SurfaceBaseAddress, 0, 63));
        dw[4] |= uint32_t(detail::u(SurfaceQPitch, 0, 14));
    }
};

// instruction 3DSTATE_VIEWPORT_STATE_POINTERS_CC (gen70.xml)
struct T3DSTATE_VIEWPORT_STATE_POINTERS_CC {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 35;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t CCViewportPointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(CCViewportPointer, 5, 31));
    }
};

// instruction 3DSTATE_VIEWPORT_STATE_POINTERS_SF_CLIP (gen70.xml)
struct T3DSTATE_VIEWPORT_STATE_POINTERS_SF_CLIP {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 33;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t SFClipViewportPointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(SFClipViewportPointer, 6, 31));
    }
};

// instruction 3DSTATE_SCISSOR_STATE_POINTERS (gen60.xml)
struct T3DSTATE_SCISSOR_STATE_POINTERS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 15;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t ScissorRectPointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(ScissorRectPointer, 5, 31));
    }
};

// instruction 3DSTATE_DRAWING_RECTANGLE (gen75.xml)
struct T3DSTATE_DRAWING_RECTANGLE {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t Legacy = 0;
    static constexpr uint32_t Core0Enabled = 1;
    static constexpr uint32_t Core1Enabled = 2;
    uint32_t DWordLength = 2;
    uint32_t CoreModeSelect = 0;
    uint32_t _3DCommandSubOpcode = 0;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ClippedDrawingRectangleXMin = 0;
    uint32_t ClippedDrawingRectangleYMin = 0;
    uint32_t ClippedDrawingRectangleXMax = 0;
    uint32_t ClippedDrawingRectangleYMax = 0;
    int32_t DrawingRectangleOriginX = 0;
    int32_t DrawingRectangleOriginY = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(CoreModeSelect, 14, 15));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ClippedDrawingRectangleXMin, 0, 15));
        dw[1] |= uint32_t(detail::u(ClippedDrawingRectangleYMin, 16, 31));
        dw[2] |= uint32_t(detail::u(ClippedDrawingRectangleXMax, 0, 15));
        dw[2] |= uint32_t(detail::u(ClippedDrawingRectangleYMax, 16, 31));
        dw[3] |= uint32_t(detail::i(DrawingRectangleOriginX, 0, 15));
        dw[3] |= uint32_t(detail::i(DrawingRectangleOriginY, 16, 31));
    }
};

// instruction 3DSTATE_MULTISAMPLE (gen80.xml)
struct T3DSTATE_MULTISAMPLE {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t CENTER = 0;
    static constexpr uint32_t UL_CORNER = 1;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 13;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t NumberofMultisamples = 0;
    uint32_t PixelLocation = 0;
    bool PixelPositionOffsetEnable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(NumberofMultisamples, 1, 3));
        dw[1] |= uint32_t(detail::u(PixelLocation, 4, 4));
        dw[1] |= uint32_t(detail::u(PixelPositionOffsetEnable, 5, 5));
    }
};

// instruction 3DSTATE_SAMPLE_MASK (gen80.xml)
struct T3DSTATE_SAMPLE_MASK {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 24;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t SampleMask = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(SampleMask, 0, 15));
    }
};

// instruction 3DSTATE_SAMPLE_PATTERN (gen90.xml)
struct T3DSTATE_SAMPLE_PATTERN {
    static constexpr uint32_t kLength = 9;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 7;
    uint32_t _3DCommandSubOpcode = 28;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    float _16xSample0YOffset = 0.0f;
    float _16xSample0XOffset = 0.0f;
    float _16xSample1YOffset = 0.0f;
    float _16xSample1XOffset = 0.0f;
    float _16xSample2YOffset = 0.0f;
    float _16xSample2XOffset = 0.0f;
    float _16xSample3YOffset = 0.0f;
    float _16xSample3XOffset = 0.0f;
    float _16xSample4YOffset = 0.0f;
    float _16xSample4XOffset = 0.0f;
    float _16xSample5YOffset = 0.0f;
    float _16xSample5XOffset = 0.0f;
    float _16xSample6YOffset = 0.0f;
    float _16xSample6XOffset = 0.0f;
    float _16xSample7YOffset = 0.0f;
    float _16xSample7XOffset = 0.0f;
    float _16xSample8YOffset = 0.0f;
    float _16xSample8XOffset = 0.0f;
    float _16xSample9YOffset = 0.0f;
    float _16xSample9XOffset = 0.0f;
    float _16xSample10YOffset = 0.0f;
    float _16xSample10XOffset = 0.0f;
    float _16xSample11YOffset = 0.0f;
    float _16xSample11XOffset = 0.0f;
    float _16xSample12YOffset = 0.0f;
    float _16xSample12XOffset = 0.0f;
    float _16xSample13YOffset = 0.0f;
    float _16xSample13XOffset = 0.0f;
    float _16xSample14YOffset = 0.0f;
    float _16xSample14XOffset = 0.0f;
    float _16xSample15YOffset = 0.0f;
    float _16xSample15XOffset = 0.0f;
    float _8xSample4YOffset = 0.0f;
    float _8xSample4XOffset = 0.0f;
    float _8xSample5YOffset = 0.0f;
    float _8xSample5XOffset = 0.0f;
    float _8xSample6YOffset = 0.0f;
    float _8xSample6XOffset = 0.0f;
    float _8xSample7YOffset = 0.0f;
    float _8xSample7XOffset = 0.0f;
    float _8xSample0YOffset = 0.0f;
    float _8xSample0XOffset = 0.0f;
    float _8xSample1YOffset = 0.0f;
    float _8xSample1XOffset = 0.0f;
    float _8xSample2YOffset = 0.0f;
    float _8xSample2XOffset = 0.0f;
    float _8xSample3YOffset = 0.0f;
    float _8xSample3XOffset = 0.0f;
    float _4xSample0YOffset = 0.0f;
    float _4xSample0XOffset = 0.0f;
    float _4xSample1YOffset = 0.0f;
    float _4xSample1XOffset = 0.0f;
    float _4xSample2YOffset = 0.0f;
    float _4xSample2XOffset = 0.0f;
    float _4xSample3YOffset = 0.0f;
    float _4xSample3XOffset = 0.0f;
    float _2xSample0YOffset = 0.0f;
    float _2xSample0XOffset = 0.0f;
    float _2xSample1YOffset = 0.0f;
    float _2xSample1XOffset = 0.0f;
    float _1xSample0YOffset = 0.0f;
    float _1xSample0XOffset = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::uf(_16xSample0YOffset, 0, 3, 4));
        dw[1] |= uint32_t(detail::uf(_16xSample0XOffset, 4, 7, 4));
        dw[1] |= uint32_t(detail::uf(_16xSample1YOffset, 8, 11, 4));
        dw[1] |= uint32_t(detail::uf(_16xSample1XOffset, 12, 15, 4));
        dw[1] |= uint32_t(detail::uf(_16xSample2YOffset, 16, 19, 4));
        dw[1] |= uint32_t(detail::uf(_16xSample2XOffset, 20, 23, 4));
        dw[1] |= uint32_t(detail::uf(_16xSample3YOffset, 24, 27, 4));
        dw[1] |= uint32_t(detail::uf(_16xSample3XOffset, 28, 31, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample4YOffset, 0, 3, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample4XOffset, 4, 7, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample5YOffset, 8, 11, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample5XOffset, 12, 15, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample6YOffset, 16, 19, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample6XOffset, 20, 23, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample7YOffset, 24, 27, 4));
        dw[2] |= uint32_t(detail::uf(_16xSample7XOffset, 28, 31, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample8YOffset, 0, 3, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample8XOffset, 4, 7, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample9YOffset, 8, 11, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample9XOffset, 12, 15, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample10YOffset, 16, 19, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample10XOffset, 20, 23, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample11YOffset, 24, 27, 4));
        dw[3] |= uint32_t(detail::uf(_16xSample11XOffset, 28, 31, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample12YOffset, 0, 3, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample12XOffset, 4, 7, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample13YOffset, 8, 11, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample13XOffset, 12, 15, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample14YOffset, 16, 19, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample14XOffset, 20, 23, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample15YOffset, 24, 27, 4));
        dw[4] |= uint32_t(detail::uf(_16xSample15XOffset, 28, 31, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample4YOffset, 0, 3, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample4XOffset, 4, 7, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample5YOffset, 8, 11, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample5XOffset, 12, 15, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample6YOffset, 16, 19, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample6XOffset, 20, 23, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample7YOffset, 24, 27, 4));
        dw[5] |= uint32_t(detail::uf(_8xSample7XOffset, 28, 31, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample0YOffset, 0, 3, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample0XOffset, 4, 7, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample1YOffset, 8, 11, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample1XOffset, 12, 15, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample2YOffset, 16, 19, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample2XOffset, 20, 23, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample3YOffset, 24, 27, 4));
        dw[6] |= uint32_t(detail::uf(_8xSample3XOffset, 28, 31, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample0YOffset, 0, 3, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample0XOffset, 4, 7, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample1YOffset, 8, 11, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample1XOffset, 12, 15, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample2YOffset, 16, 19, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample2XOffset, 20, 23, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample3YOffset, 24, 27, 4));
        dw[7] |= uint32_t(detail::uf(_4xSample3XOffset, 28, 31, 4));
        dw[8] |= uint32_t(detail::uf(_2xSample0YOffset, 0, 3, 4));
        dw[8] |= uint32_t(detail::uf(_2xSample0XOffset, 4, 7, 4));
        dw[8] |= uint32_t(detail::uf(_2xSample1YOffset, 8, 11, 4));
        dw[8] |= uint32_t(detail::uf(_2xSample1XOffset, 12, 15, 4));
        dw[8] |= uint32_t(detail::uf(_1xSample0YOffset, 16, 19, 4));
        dw[8] |= uint32_t(detail::uf(_1xSample0XOffset, 20, 23, 4));
    }
};

// instruction 3DSTATE_BINDING_TABLE_POINTERS_VS (gen125.xml)
struct T3DSTATE_BINDING_TABLE_POINTERS_VS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 38;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoVSBindingTable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoVSBindingTable, 5, 20));
    }
};

// instruction 3DSTATE_BINDING_TABLE_POINTERS_HS (gen125.xml)
struct T3DSTATE_BINDING_TABLE_POINTERS_HS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 39;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoHSBindingTable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoHSBindingTable, 5, 20));
    }
};

// instruction 3DSTATE_BINDING_TABLE_POINTERS_DS (gen125.xml)
struct T3DSTATE_BINDING_TABLE_POINTERS_DS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 40;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoDSBindingTable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoDSBindingTable, 5, 20));
    }
};

// instruction 3DSTATE_BINDING_TABLE_POINTERS_GS (gen125.xml)
struct T3DSTATE_BINDING_TABLE_POINTERS_GS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 41;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoGSBindingTable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoGSBindingTable, 5, 20));
    }
};

// instruction 3DSTATE_BINDING_TABLE_POINTERS_PS (gen125.xml)
struct T3DSTATE_BINDING_TABLE_POINTERS_PS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 42;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoPSBindingTable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoPSBindingTable, 5, 20));
    }
};

// instruction 3DSTATE_SAMPLER_STATE_POINTERS_VS (gen70.xml)
struct T3DSTATE_SAMPLER_STATE_POINTERS_VS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 43;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoVSSamplerState = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoVSSamplerState, 5, 31));
    }
};

// instruction 3DSTATE_SAMPLER_STATE_POINTERS_HS (gen70.xml)
struct T3DSTATE_SAMPLER_STATE_POINTERS_HS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 44;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoHSSamplerState = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoHSSamplerState, 5, 31));
    }
};

// instruction 3DSTATE_SAMPLER_STATE_POINTERS_DS (gen70.xml)
struct T3DSTATE_SAMPLER_STATE_POINTERS_DS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 45;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoDSSamplerState = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoDSSamplerState, 5, 31));
    }
};

// instruction 3DSTATE_SAMPLER_STATE_POINTERS_GS (gen70.xml)
struct T3DSTATE_SAMPLER_STATE_POINTERS_GS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 46;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoGSSamplerState = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoGSSamplerState, 5, 31));
    }
};

// instruction 3DSTATE_SAMPLER_STATE_POINTERS_PS (gen70.xml)
struct T3DSTATE_SAMPLER_STATE_POINTERS_PS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 47;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint64_t PointertoPSSamplerState = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::a(PointertoPSSamplerState, 5, 31));
    }
};

// struct 3DSTATE_CONSTANT_BODY (gen80.xml)
struct T3DSTATE_CONSTANT_BODY {
    static constexpr uint32_t kLength = 10;
    uint32_t ReadLength[4]{};
    uint64_t Buffer[4]{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(ReadLength[0], 0, 15));
        dw[0] |= uint32_t(detail::u(ReadLength[1], 16, 31));
        dw[1] |= uint32_t(detail::u(ReadLength[2], 0, 15));
        dw[1] |= uint32_t(detail::u(ReadLength[3], 16, 31));
        detail::put2(dw + 2, detail::a(Buffer[0], 5, 63));
        detail::put2(dw + 4, detail::a(Buffer[1], 5, 63));
        detail::put2(dw + 6, detail::a(Buffer[2], 5, 63));
        detail::put2(dw + 8, detail::a(Buffer[3], 5, 63));
    }
};

// instruction 3DSTATE_CONSTANT_VS (gen90.xml)
struct T3DSTATE_CONSTANT_VS {
    static constexpr uint32_t kLength = 11;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 9;
    uint32_t MOCS = 0;
    uint32_t _3DCommandSubOpcode = 21;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    T3DSTATE_CONSTANT_BODY ConstantBody{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        ConstantBody.pack(dw + 1);
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(MOCS, 8, 14));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction 3DSTATE_CONSTANT_HS (gen90.xml)
struct T3DSTATE_CONSTANT_HS {
    static constexpr uint32_t kLength = 11;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 9;
    uint32_t MOCS = 0;
    uint32_t _3DCommandSubOpcode = 25;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    T3DSTATE_CONSTANT_BODY ConstantBody{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        ConstantBody.pack(dw + 1);
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(MOCS, 8, 14));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction 3DSTATE_CONSTANT_DS (gen90.xml)
struct T3DSTATE_CONSTANT_DS {
    static constexpr uint32_t kLength = 11;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 9;
    uint32_t MOCS = 0;
    uint32_t _3DCommandSubOpcode = 26;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    T3DSTATE_CONSTANT_BODY ConstantBody{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        ConstantBody.pack(dw + 1);
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(MOCS, 8, 14));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction 3DSTATE_CONSTANT_GS (gen90.xml)
struct T3DSTATE_CONSTANT_GS {
    static constexpr uint32_t kLength = 11;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 9;
    uint32_t MOCS = 0;
    uint32_t _3DCommandSubOpcode = 22;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    T3DSTATE_CONSTANT_BODY ConstantBody{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        ConstantBody.pack(dw + 1);
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(MOCS, 8, 14));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction 3DSTATE_CONSTANT_PS (gen110.xml)
struct T3DSTATE_CONSTANT_PS {
    static constexpr uint32_t kLength = 11;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 9;
    uint32_t MOCS = 0;
    uint32_t DisableGatheratSetShaderHint = 0;
    uint32_t _3DCommandSubOpcode = 23;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    T3DSTATE_CONSTANT_BODY ConstantBody{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        ConstantBody.pack(dw + 1);
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(MOCS, 8, 14));
        dw[0] |= uint32_t(detail::u(DisableGatheratSetShaderHint, 15, 15));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// struct 3DSTATE_CONSTANT_ALL_DATA (gen120.xml)
struct T3DSTATE_CONSTANT_ALL_DATA {
    static constexpr uint32_t kLength = 2;
    uint32_t ConstantBufferReadLength = 0;
    uint64_t PointerToConstantBuffer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(ConstantBufferReadLength, 0, 4));
        detail::put2(dw + 0, detail::a(PointerToConstantBuffer, 5, 63));
    }
};

// instruction 3DSTATE_CONSTANT_ALL (gen120.xml)
struct T3DSTATE_CONSTANT_ALL {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t ShaderUpdateEnable = 0;
    bool VertexShaderUpdateEnable = false;
    bool HullShaderUpdateEnable = false;
    bool DomainShaderUpdateEnable = false;
    bool GeometryShaderUpdateEnable = false;
    bool PixelShaderUpdateEnable = false;
    uint32_t _3DCommandSubOpcode = 109;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t MOCS = 0;
    uint32_t PointerBufferMask = 0;
    bool UpdateMode = false;
    // variable length: 64-bit elements from dword 2 bit 0, appended by the caller:
    //   Constant Body (bits 0..63, 3DSTATE_CONSTANT_ALL_DATA)
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(ShaderUpdateEnable, 8, 12));
        dw[0] |= uint32_t(detail::u(VertexShaderUpdateEnable, 8, 8));
        dw[0] |= uint32_t(detail::u(HullShaderUpdateEnable, 9, 9));
        dw[0] |= uint32_t(detail::u(DomainShaderUpdateEnable, 10, 10));
        dw[0] |= uint32_t(detail::u(GeometryShaderUpdateEnable, 11, 11));
        dw[0] |= uint32_t(detail::u(PixelShaderUpdateEnable, 12, 12));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(MOCS, 0, 6));
        dw[1] |= uint32_t(detail::u(PointerBufferMask, 16, 19));
        dw[1] |= uint32_t(detail::u(UpdateMode, 31, 31));
    }
};

// instruction 3DSTATE_PRIMITIVE_REPLICATION (gen120.xml)
struct T3DSTATE_PRIMITIVE_REPLICATION {
    static constexpr uint32_t kLength = 6;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 4;
    uint32_t _3DCommandSubOpcode = 108;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ReplicationCount = 0;
    uint32_t ReplicaMask = 0;
    uint32_t ViewportOffset[16]{};
    uint32_t RTAIOffset[16]{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ReplicationCount, 0, 3));
        dw[1] |= uint32_t(detail::u(ReplicaMask, 16, 31));
        dw[2] |= uint32_t(detail::u(ViewportOffset[0], 0, 3));
        dw[2] |= uint32_t(detail::u(ViewportOffset[1], 4, 7));
        dw[2] |= uint32_t(detail::u(ViewportOffset[2], 8, 11));
        dw[2] |= uint32_t(detail::u(ViewportOffset[3], 12, 15));
        dw[2] |= uint32_t(detail::u(ViewportOffset[4], 16, 19));
        dw[2] |= uint32_t(detail::u(ViewportOffset[5], 20, 23));
        dw[2] |= uint32_t(detail::u(ViewportOffset[6], 24, 27));
        dw[2] |= uint32_t(detail::u(ViewportOffset[7], 28, 31));
        dw[3] |= uint32_t(detail::u(ViewportOffset[8], 0, 3));
        dw[3] |= uint32_t(detail::u(ViewportOffset[9], 4, 7));
        dw[3] |= uint32_t(detail::u(ViewportOffset[10], 8, 11));
        dw[3] |= uint32_t(detail::u(ViewportOffset[11], 12, 15));
        dw[3] |= uint32_t(detail::u(ViewportOffset[12], 16, 19));
        dw[3] |= uint32_t(detail::u(ViewportOffset[13], 20, 23));
        dw[3] |= uint32_t(detail::u(ViewportOffset[14], 24, 27));
        dw[3] |= uint32_t(detail::u(ViewportOffset[15], 28, 31));
        dw[4] |= uint32_t(detail::u(RTAIOffset[0], 0, 3));
        dw[4] |= uint32_t(detail::u(RTAIOffset[1], 4, 7));
        dw[4] |= uint32_t(detail::u(RTAIOffset[2], 8, 11));
        dw[4] |= uint32_t(detail::u(RTAIOffset[3], 12, 15));
        dw[4] |= uint32_t(detail::u(RTAIOffset[4], 16, 19));
        dw[4] |= uint32_t(detail::u(RTAIOffset[5], 20, 23));
        dw[4] |= uint32_t(detail::u(RTAIOffset[6], 24, 27));
        dw[4] |= uint32_t(detail::u(RTAIOffset[7], 28, 31));
        dw[5] |= uint32_t(detail::u(RTAIOffset[8], 0, 3));
        dw[5] |= uint32_t(detail::u(RTAIOffset[9], 4, 7));
        dw[5] |= uint32_t(detail::u(RTAIOffset[10], 8, 11));
        dw[5] |= uint32_t(detail::u(RTAIOffset[11], 12, 15));
        dw[5] |= uint32_t(detail::u(RTAIOffset[12], 16, 19));
        dw[5] |= uint32_t(detail::u(RTAIOffset[13], 20, 23));
        dw[5] |= uint32_t(detail::u(RTAIOffset[14], 24, 27));
        dw[5] |= uint32_t(detail::u(RTAIOffset[15], 28, 31));
    }
};

// instruction 3DSTATE_AA_LINE_PARAMETERS (gen80.xml)
struct T3DSTATE_AA_LINE_PARAMETERS {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 10;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    float AACoverageSlope = 0.0f;
    float AAPointCoverageSlope = 0.0f;
    float AACoverageBias = 0.0f;
    float AAPointCoverageBias = 0.0f;
    float AACoverageEndCapSlope = 0.0f;
    float AAPointCoverageEndCapSlope = 0.0f;
    float AACoverageEndCapBias = 0.0f;
    float AAPointCoverageEndCapBias = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::uf(AACoverageSlope, 0, 7, 8));
        dw[1] |= uint32_t(detail::uf(AAPointCoverageSlope, 8, 15, 8));
        dw[1] |= uint32_t(detail::uf(AACoverageBias, 16, 23, 8));
        dw[1] |= uint32_t(detail::uf(AAPointCoverageBias, 24, 31, 8));
        dw[2] |= uint32_t(detail::uf(AACoverageEndCapSlope, 0, 7, 8));
        dw[2] |= uint32_t(detail::uf(AAPointCoverageEndCapSlope, 8, 15, 8));
        dw[2] |= uint32_t(detail::uf(AACoverageEndCapBias, 16, 23, 8));
        dw[2] |= uint32_t(detail::uf(AAPointCoverageEndCapBias, 24, 31, 8));
    }
};

// instruction 3DSTATE_POLY_STIPPLE_OFFSET (gen40.xml)
struct T3DSTATE_POLY_STIPPLE_OFFSET {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 6;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t PolygonStippleYOffset = 0;
    uint32_t PolygonStippleXOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(PolygonStippleYOffset, 0, 4));
        dw[1] |= uint32_t(detail::u(PolygonStippleXOffset, 8, 12));
    }
};

// instruction 3DSTATE_POLY_STIPPLE_PATTERN (gen40.xml)
struct T3DSTATE_POLY_STIPPLE_PATTERN {
    static constexpr uint32_t kLength = 33;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 31;
    uint32_t _3DCommandSubOpcode = 7;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t PatternRow[32]{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(PatternRow[0], 0, 31));
        dw[2] |= uint32_t(detail::u(PatternRow[1], 0, 31));
        dw[3] |= uint32_t(detail::u(PatternRow[2], 0, 31));
        dw[4] |= uint32_t(detail::u(PatternRow[3], 0, 31));
        dw[5] |= uint32_t(detail::u(PatternRow[4], 0, 31));
        dw[6] |= uint32_t(detail::u(PatternRow[5], 0, 31));
        dw[7] |= uint32_t(detail::u(PatternRow[6], 0, 31));
        dw[8] |= uint32_t(detail::u(PatternRow[7], 0, 31));
        dw[9] |= uint32_t(detail::u(PatternRow[8], 0, 31));
        dw[10] |= uint32_t(detail::u(PatternRow[9], 0, 31));
        dw[11] |= uint32_t(detail::u(PatternRow[10], 0, 31));
        dw[12] |= uint32_t(detail::u(PatternRow[11], 0, 31));
        dw[13] |= uint32_t(detail::u(PatternRow[12], 0, 31));
        dw[14] |= uint32_t(detail::u(PatternRow[13], 0, 31));
        dw[15] |= uint32_t(detail::u(PatternRow[14], 0, 31));
        dw[16] |= uint32_t(detail::u(PatternRow[15], 0, 31));
        dw[17] |= uint32_t(detail::u(PatternRow[16], 0, 31));
        dw[18] |= uint32_t(detail::u(PatternRow[17], 0, 31));
        dw[19] |= uint32_t(detail::u(PatternRow[18], 0, 31));
        dw[20] |= uint32_t(detail::u(PatternRow[19], 0, 31));
        dw[21] |= uint32_t(detail::u(PatternRow[20], 0, 31));
        dw[22] |= uint32_t(detail::u(PatternRow[21], 0, 31));
        dw[23] |= uint32_t(detail::u(PatternRow[22], 0, 31));
        dw[24] |= uint32_t(detail::u(PatternRow[23], 0, 31));
        dw[25] |= uint32_t(detail::u(PatternRow[24], 0, 31));
        dw[26] |= uint32_t(detail::u(PatternRow[25], 0, 31));
        dw[27] |= uint32_t(detail::u(PatternRow[26], 0, 31));
        dw[28] |= uint32_t(detail::u(PatternRow[27], 0, 31));
        dw[29] |= uint32_t(detail::u(PatternRow[28], 0, 31));
        dw[30] |= uint32_t(detail::u(PatternRow[29], 0, 31));
        dw[31] |= uint32_t(detail::u(PatternRow[30], 0, 31));
        dw[32] |= uint32_t(detail::u(PatternRow[31], 0, 31));
    }
};

// instruction 3DSTATE_LINE_STIPPLE (gen70.xml)
struct T3DSTATE_LINE_STIPPLE {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 8;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t LineStipplePattern = 0;
    uint32_t CurrentStippleIndex = 0;
    uint32_t CurrentRepeatCounter = 0;
    bool ModifyEnableCurrentRepeatCounterCurrentStippleIndex = false;
    uint32_t LineStippleRepeatCount = 0;
    float LineStippleInverseRepeatCount = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(LineStipplePattern, 0, 15));
        dw[1] |= uint32_t(detail::u(CurrentStippleIndex, 16, 19));
        dw[1] |= uint32_t(detail::u(CurrentRepeatCounter, 21, 29));
        dw[1] |= uint32_t(detail::u(ModifyEnableCurrentRepeatCounterCurrentStippleIndex, 31, 31));
        dw[2] |= uint32_t(detail::u(LineStippleRepeatCount, 0, 8));
        dw[2] |= uint32_t(detail::uf(LineStippleInverseRepeatCount, 15, 31, 16));
    }
};

// instruction 3DSTATE_WM_CHROMAKEY (gen80.xml)
struct T3DSTATE_WM_CHROMAKEY {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 76;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool ChromaKeyKillEnable = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ChromaKeyKillEnable, 31, 31));
    }
};

// instruction 3DSTATE_SO_BUFFER (gen80.xml)
struct T3DSTATE_SO_BUFFER {
    static constexpr uint32_t kLength = 8;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 6;
    uint32_t _3DCommandSubOpcode = 24;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool StreamOutputBufferOffsetAddressEnable = false;
    bool StreamOffsetWriteEnable = false;
    uint32_t MOCS = 0;
    uint32_t SOBufferIndex = 0;
    bool SOBufferEnable = false;
    uint64_t SurfaceBaseAddress = 0;
    uint32_t SurfaceSize = 0;
    uint64_t StreamOutputBufferOffsetAddress = 0;
    uint32_t StreamOffset = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(StreamOutputBufferOffsetAddressEnable, 20, 20));
        dw[1] |= uint32_t(detail::u(StreamOffsetWriteEnable, 21, 21));
        dw[1] |= uint32_t(detail::u(MOCS, 22, 28));
        dw[1] |= uint32_t(detail::u(SOBufferIndex, 29, 30));
        dw[1] |= uint32_t(detail::u(SOBufferEnable, 31, 31));
        detail::put2(dw + 2, detail::a(SurfaceBaseAddress, 2, 47));
        dw[4] |= uint32_t(detail::u(SurfaceSize, 0, 29));
        detail::put2(dw + 5, detail::a(StreamOutputBufferOffsetAddress, 2, 47));
        dw[7] |= uint32_t(detail::u(StreamOffset, 0, 31));
    }
};

// struct SO_DECL (gen70.xml)
struct SO_DECL {
    static constexpr uint32_t kLength = 1;
    uint32_t ComponentMask = 0;
    uint32_t RegisterIndex = 0;
    bool HoleFlag = false;
    uint32_t OutputBufferSlot = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(ComponentMask, 0, 3));
        dw[0] |= uint32_t(detail::u(RegisterIndex, 4, 9));
        dw[0] |= uint32_t(detail::u(HoleFlag, 11, 11));
        dw[0] |= uint32_t(detail::u(OutputBufferSlot, 12, 13));
    }
};

// struct SO_DECL_ENTRY (gen70.xml)
struct SO_DECL_ENTRY {
    static constexpr uint32_t kLength = 2;
    SO_DECL Stream0Decl{};
    SO_DECL Stream1Decl{};
    SO_DECL Stream2Decl{};
    SO_DECL Stream3Decl{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::st(Stream0Decl, 0, 15));
        dw[0] |= uint32_t(detail::st(Stream1Decl, 16, 31));
        dw[1] |= uint32_t(detail::st(Stream2Decl, 0, 15));
        dw[1] |= uint32_t(detail::st(Stream3Decl, 16, 31));
    }
};

// instruction 3DSTATE_SO_DECL_LIST (gen70.xml)
struct T3DSTATE_SO_DECL_LIST {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 23;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t StreamtoBufferSelects0 = 0;
    uint32_t StreamtoBufferSelects1 = 0;
    uint32_t StreamtoBufferSelects2 = 0;
    uint32_t StreamtoBufferSelects3 = 0;
    uint32_t NumEntries0 = 0;
    uint32_t NumEntries1 = 0;
    uint32_t NumEntries2 = 0;
    uint32_t NumEntries3 = 0;
    // variable length: 64-bit elements from dword 3 bit 0, appended by the caller:
    //   Entry (bits 0..63, SO_DECL_ENTRY)
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 8));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(StreamtoBufferSelects0, 0, 3));
        dw[1] |= uint32_t(detail::u(StreamtoBufferSelects1, 4, 7));
        dw[1] |= uint32_t(detail::u(StreamtoBufferSelects2, 8, 11));
        dw[1] |= uint32_t(detail::u(StreamtoBufferSelects3, 12, 15));
        dw[2] |= uint32_t(detail::u(NumEntries0, 0, 7));
        dw[2] |= uint32_t(detail::u(NumEntries1, 8, 15));
        dw[2] |= uint32_t(detail::u(NumEntries2, 16, 23));
        dw[2] |= uint32_t(detail::u(NumEntries3, 24, 31));
    }
};

// instruction 3DSTATE_DEPTH_BOUNDS (gen120.xml)
struct T3DSTATE_DEPTH_BOUNDS {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    uint32_t Length = 2;
    bool DepthBoundsTestValueModifyDisable = false;
    bool DepthBoundsTestEnableModifyDisable = false;
    uint32_t _3DSTATECommandSubOpcode = 113;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t DepthBoundsTestEnable = 0;
    float DepthBoundsTestMinValue = 0.0f;
    float DepthBoundsTestMaxValue = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(Length, 0, 7));
        dw[0] |= uint32_t(detail::u(DepthBoundsTestValueModifyDisable, 14, 14));
        dw[0] |= uint32_t(detail::u(DepthBoundsTestEnableModifyDisable, 15, 15));
        dw[0] |= uint32_t(detail::u(_3DSTATECommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DepthBoundsTestEnable, 0, 0));
        dw[2] |= uint32_t(detail::f(DepthBoundsTestMinValue, 0));
        dw[3] |= uint32_t(detail::f(DepthBoundsTestMaxValue, 0));
    }
};

// instruction 3DSTATE_GATHER_POOL_ALLOC (gen80.xml)
struct T3DSTATE_GATHER_POOL_ALLOC {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 2;
    uint32_t _3DCommandSubOpcode = 26;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t MOCS = 0;
    bool GatherPoolEnable = false;
    uint64_t GatherPoolBaseAddress = 0;
    uint32_t GatherPoolBufferSize = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(MOCS, 0, 6));
        dw[1] |= uint32_t(detail::u(GatherPoolEnable, 11, 11));
        detail::put2(dw + 1, detail::a(GatherPoolBaseAddress, 12, 63));
        dw[3] |= uint32_t(detail::u(GatherPoolBufferSize, 12, 31));
    }
};

// instruction 3DPRIMITIVE (gen125.xml)
struct T3DPRIMITIVE {
    static constexpr uint32_t kLength = 7;
    // fields extend beyond kLength: pack(dw, n) writes n (kLength..kMaxLength) dwords, the
    // parts beyond n are dropped; set DWordLength = n - kBias
    static constexpr uint32_t kMaxLength = 10;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t SEQUENTIAL = 0;
    static constexpr uint32_t RANDOM = 1;
    uint32_t DWordLength = 5;
    bool PredicateEnable = false;
    bool UAVCoherencyRequired = false;
    bool IndirectParameterEnable = false;
    uint32_t ExtendedParametersPresent = 0;
    uint32_t TBIMREnable = 0;
    uint32_t _3DCommandSubOpcode = 0;
    uint32_t _3DCommandOpcode = 3;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t PrimitiveTopologyType = 0;
    uint32_t VertexAccessType = 0;
    bool EndOffsetEnable = false;
    uint32_t VertexCountPerInstance = 0;
    uint32_t StartVertexLocation = 0;
    uint32_t InstanceCount = 0;
    uint32_t StartInstanceLocation = 0;
    int32_t BaseVertexLocation = 0;
    uint32_t ExtendedParameter0 = 0;
    uint32_t ExtendedParameter1 = 0;
    uint32_t ExtendedParameter2 = 0;
    void pack(uint32_t* dw, uint32_t n = kLength) const {
        for (uint32_t i = 0; i < n; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(PredicateEnable, 8, 8));
        dw[0] |= uint32_t(detail::u(UAVCoherencyRequired, 9, 9));
        dw[0] |= uint32_t(detail::u(IndirectParameterEnable, 10, 10));
        dw[0] |= uint32_t(detail::u(ExtendedParametersPresent, 11, 11));
        dw[0] |= uint32_t(detail::u(TBIMREnable, 13, 13));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(PrimitiveTopologyType, 0, 5));
        dw[1] |= uint32_t(detail::u(VertexAccessType, 8, 8));
        dw[1] |= uint32_t(detail::u(EndOffsetEnable, 9, 9));
        dw[2] |= uint32_t(detail::u(VertexCountPerInstance, 0, 31));
        dw[3] |= uint32_t(detail::u(StartVertexLocation, 0, 31));
        dw[4] |= uint32_t(detail::u(InstanceCount, 0, 31));
        dw[5] |= uint32_t(detail::u(StartInstanceLocation, 0, 31));
        dw[6] |= uint32_t(detail::i(BaseVertexLocation, 0, 31));
        if (n > 7) dw[7] |= uint32_t(detail::u(ExtendedParameter0, 0, 31));
        if (n > 8) dw[8] |= uint32_t(detail::u(ExtendedParameter1, 0, 31));
        if (n > 9) dw[9] |= uint32_t(detail::u(ExtendedParameter2, 0, 31));
    }
};

// struct RENDER_SURFACE_STATE (xe2.xml)
struct RENDER_SURFACE_STATE {
    static constexpr uint32_t kLength = 16;
    static constexpr uint32_t NORMAL_MODE = 0;
    static constexpr uint32_t PROGRESSIVE_FRAME = 2;
    static constexpr uint32_t INTERLACED_FRAME = 3;
    static constexpr uint32_t WriteOnlyCache = 0;
    static constexpr uint32_t ReadWriteCache = 1;
    static constexpr uint32_t LINEAR = 0;
    static constexpr uint32_t TILE64 = 1;
    static constexpr uint32_t XMAJOR = 2;
    static constexpr uint32_t TILE4 = 3;
    static constexpr uint32_t HALIGN_16 = 0;
    static constexpr uint32_t HALIGN_32 = 1;
    static constexpr uint32_t HALIGN_64 = 2;
    static constexpr uint32_t HALIGN_128 = 3;
    static constexpr uint32_t VALIGN_4 = 1;
    static constexpr uint32_t VALIGN_8 = 2;
    static constexpr uint32_t VALIGN_16 = 3;
    static constexpr uint32_t MULTISAMPLECOUNT_1 = 0;
    static constexpr uint32_t MULTISAMPLECOUNT_2 = 1;
    static constexpr uint32_t MULTISAMPLECOUNT_4 = 2;
    static constexpr uint32_t MULTISAMPLECOUNT_8 = 3;
    static constexpr uint32_t MULTISAMPLECOUNT_16 = 4;
    static constexpr uint32_t MSFMT_MSS = 0;
    static constexpr uint32_t MSFMT_DEPTH_STENCIL = 1;
    static constexpr uint32_t _0DEG = 0;
    static constexpr uint32_t _90DEG = 1;
    static constexpr uint32_t _180DEG = 2;
    static constexpr uint32_t _270DEG = 3;
    static constexpr uint32_t AUX_NONE = 0;
    static constexpr uint32_t AUX_APPEND = 1;
    static constexpr uint32_t AUX_MCS = 2;
    bool CubeFaceEnablePositiveZ = false;
    bool CubeFaceEnableNegativeZ = false;
    bool CubeFaceEnablePositiveY = false;
    bool CubeFaceEnableNegativeY = false;
    bool CubeFaceEnablePositiveX = false;
    bool CubeFaceEnableNegativeX = false;
    uint32_t MediaBoundaryPixelMode = 0;
    uint32_t RenderCacheReadWriteMode = 0;
    bool EnableSamplerRoutetoLSC = false;
    uint32_t VerticalLineStrideOffset = 0;
    uint32_t VerticalLineStride = 0;
    uint32_t TileMode = 0;
    uint32_t SurfaceHorizontalAlignment = 0;
    uint32_t SurfaceVerticalAlignment = 0;
    uint32_t SurfaceFormat = 0;
    bool SurfaceArray = false;
    uint32_t SurfaceType = 0;
    uint32_t SurfaceQPitch = 0;
    bool SampleTapDiscardDisable = false;
    bool CornerTexelMode = false;
    uint32_t BaseMipLevel = 0;
    uint32_t MOCS = 0;
    uint32_t Width = 0;
    uint32_t Height = 0;
    bool DepthStencilResource = false;
    uint32_t SurfacePitch = 0;
    uint32_t Depth = 0;
    uint32_t MultisamplePositionPaletteIndex = 0;
    uint32_t NumberofMultisamples = 0;
    uint32_t MultisampledSurfaceStorageFormat = 0;
    uint32_t RenderTargetViewExtent = 0;
    uint32_t MinimumArrayElement = 0;
    uint32_t RenderTargetAndSampleUnormRotation = 0;
    uint32_t MIPCountLOD = 0;
    uint32_t SurfaceMinLOD = 0;
    uint32_t MipTailStartLOD = 0;
    uint32_t L1CacheControl = 0;
    bool EWADisableForCube = false;
    uint32_t YOffset = 0;
    uint32_t XOffset = 0;
    uint32_t AuxiliarySurfaceMode = 0;
    uint32_t YOffsetforUorUVPlane = 0;
    uint32_t AuxiliarySurfacePitch = 0;
    bool YUVInterpolationEnable = false;
    uint32_t XOffsetforUorUVPlane = 0;
    uint32_t AuxiliarySurfaceQPitch = 0;
    float ResourceMinLOD = 0.0f;
    uint32_t ShaderChannelSelectAlpha = 0;
    uint32_t ShaderChannelSelectBlue = 0;
    uint32_t ShaderChannelSelectGreen = 0;
    uint32_t ShaderChannelSelectRed = 0;
    uint64_t SurfaceBaseAddress = 0;
    uint32_t MipRegionWidthInLog2 = 0;
    uint64_t AppendCounterAddress = 0;
    uint32_t MipRegionHeightInLog2 = 0;
    bool ProceduralTexture = false;
    uint64_t AuxiliarySurfaceBaseAddress = 0;
    uint32_t YOffsetforVPlane = 0;
    uint32_t XOffsetforVPlane = 0;
    uint32_t CompressionFormat = 0;
    uint32_t MipRegionDepthInLog2 = 0;
    bool Disallowlowqualityfiltering = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(CubeFaceEnablePositiveZ, 0, 0));
        dw[0] |= uint32_t(detail::u(CubeFaceEnableNegativeZ, 1, 1));
        dw[0] |= uint32_t(detail::u(CubeFaceEnablePositiveY, 2, 2));
        dw[0] |= uint32_t(detail::u(CubeFaceEnableNegativeY, 3, 3));
        dw[0] |= uint32_t(detail::u(CubeFaceEnablePositiveX, 4, 4));
        dw[0] |= uint32_t(detail::u(CubeFaceEnableNegativeX, 5, 5));
        dw[0] |= uint32_t(detail::u(MediaBoundaryPixelMode, 6, 7));
        dw[0] |= uint32_t(detail::u(RenderCacheReadWriteMode, 8, 8));
        dw[0] |= uint32_t(detail::u(EnableSamplerRoutetoLSC, 9, 9));
        dw[0] |= uint32_t(detail::u(VerticalLineStrideOffset, 10, 10));
        dw[0] |= uint32_t(detail::u(VerticalLineStride, 11, 11));
        dw[0] |= uint32_t(detail::u(TileMode, 12, 13));
        dw[0] |= uint32_t(detail::u(SurfaceHorizontalAlignment, 14, 15));
        dw[0] |= uint32_t(detail::u(SurfaceVerticalAlignment, 16, 17));
        dw[0] |= uint32_t(detail::u(SurfaceFormat, 18, 26));
        dw[0] |= uint32_t(detail::u(SurfaceArray, 28, 28));
        dw[0] |= uint32_t(detail::u(SurfaceType, 29, 31));
        dw[1] |= uint32_t(detail::u(SurfaceQPitch, 0, 14));
        dw[1] |= uint32_t(detail::u(SampleTapDiscardDisable, 15, 15));
        dw[1] |= uint32_t(detail::u(CornerTexelMode, 18, 18));
        dw[1] |= uint32_t(detail::u(BaseMipLevel, 19, 23));
        dw[1] |= uint32_t(detail::u(MOCS, 24, 30));
        dw[2] |= uint32_t(detail::u(Width, 0, 13));
        dw[2] |= uint32_t(detail::u(Height, 16, 29));
        dw[2] |= uint32_t(detail::u(DepthStencilResource, 31, 31));
        dw[3] |= uint32_t(detail::u(SurfacePitch, 0, 17));
        dw[3] |= uint32_t(detail::u(Depth, 21, 31));
        dw[4] |= uint32_t(detail::u(MultisamplePositionPaletteIndex, 0, 2));
        dw[4] |= uint32_t(detail::u(NumberofMultisamples, 3, 5));
        dw[4] |= uint32_t(detail::u(MultisampledSurfaceStorageFormat, 6, 6));
        dw[4] |= uint32_t(detail::u(RenderTargetViewExtent, 7, 17));
        dw[4] |= uint32_t(detail::u(MinimumArrayElement, 18, 28));
        dw[4] |= uint32_t(detail::u(RenderTargetAndSampleUnormRotation, 29, 30));
        dw[5] |= uint32_t(detail::u(MIPCountLOD, 0, 3));
        dw[5] |= uint32_t(detail::u(SurfaceMinLOD, 4, 7));
        dw[5] |= uint32_t(detail::u(MipTailStartLOD, 8, 11));
        dw[5] |= uint32_t(detail::u(L1CacheControl, 16, 18));
        dw[5] |= uint32_t(detail::u(EWADisableForCube, 20, 20));
        dw[5] |= uint32_t(detail::u(YOffset, 21, 23));
        dw[5] |= uint32_t(detail::u(XOffset, 25, 31));
        dw[6] |= uint32_t(detail::u(AuxiliarySurfaceMode, 0, 2));
        dw[6] |= uint32_t(detail::u(YOffsetforUorUVPlane, 0, 13));
        dw[6] |= uint32_t(detail::u(AuxiliarySurfacePitch, 3, 12));
        dw[6] |= uint32_t(detail::u(YUVInterpolationEnable, 15, 15));
        dw[6] |= uint32_t(detail::u(XOffsetforUorUVPlane, 16, 29));
        dw[6] |= uint32_t(detail::u(AuxiliarySurfaceQPitch, 16, 30));
        dw[7] |= uint32_t(detail::uf(ResourceMinLOD, 0, 11, 8));
        dw[7] |= uint32_t(detail::u(ShaderChannelSelectAlpha, 16, 18));
        dw[7] |= uint32_t(detail::u(ShaderChannelSelectBlue, 19, 21));
        dw[7] |= uint32_t(detail::u(ShaderChannelSelectGreen, 22, 24));
        dw[7] |= uint32_t(detail::u(ShaderChannelSelectRed, 25, 27));
        detail::put2(dw + 8, detail::a(SurfaceBaseAddress, 0, 63));
        dw[10] |= uint32_t(detail::u(MipRegionWidthInLog2, 0, 3));
        detail::put2(dw + 10, detail::a(AppendCounterAddress, 2, 63));
        dw[10] |= uint32_t(detail::u(MipRegionHeightInLog2, 4, 7));
        dw[10] |= uint32_t(detail::u(ProceduralTexture, 11, 11));
        detail::put2(dw + 10, detail::a(AuxiliarySurfaceBaseAddress, 12, 63));
        dw[11] |= uint32_t(detail::u(YOffsetforVPlane, 0, 13));
        dw[11] |= uint32_t(detail::u(XOffsetforVPlane, 16, 29));
        dw[12] |= uint32_t(detail::u(CompressionFormat, 0, 3));
        dw[12] |= uint32_t(detail::u(MipRegionDepthInLog2, 4, 7));
        dw[13] |= uint32_t(detail::u(Disallowlowqualityfiltering, 31, 31));
    }
};

// struct SAMPLER_STATE (gen120.xml)
struct SAMPLER_STATE {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t LEGACY = 0;
    static constexpr uint32_t EWAApproximation = 1;
    static constexpr uint32_t MAPFILTER_NEAREST = 0;
    static constexpr uint32_t MAPFILTER_LINEAR = 1;
    static constexpr uint32_t MAPFILTER_ANISOTROPIC = 2;
    static constexpr uint32_t MAPFILTER_MONO = 6;
    static constexpr uint32_t MIPFILTER_NONE = 0;
    static constexpr uint32_t MIPFILTER_NEAREST = 1;
    static constexpr uint32_t MIPFILTER_LINEAR = 3;
    static constexpr uint32_t CLAMP_MODE_NONE = 0;
    static constexpr uint32_t CLAMP_MODE_OGL = 2;
    static constexpr uint32_t DX10OGL = 0;
    static constexpr uint32_t DX9 = 1;
    static constexpr uint32_t PROGRAMMED = 0;
    static constexpr uint32_t OVERRIDE = 1;
    static constexpr uint32_t PREFILTEROP_ALWAYS = 0;
    static constexpr uint32_t PREFILTEROP_NEVER = 1;
    static constexpr uint32_t PREFILTEROP_LESS = 2;
    static constexpr uint32_t PREFILTEROP_EQUAL = 3;
    static constexpr uint32_t PREFILTEROP_LEQUAL = 4;
    static constexpr uint32_t PREFILTEROP_GREATER = 5;
    static constexpr uint32_t PREFILTEROP_NOTEQUAL = 6;
    static constexpr uint32_t PREFILTEROP_GEQUAL = 7;
    static constexpr uint32_t KEYFILTER_KILL_ON_ANY_MATCH = 0;
    static constexpr uint32_t KEYFILTER_REPLACE_BLACK = 1;
    static constexpr uint32_t MIPNONE = 0;
    static constexpr uint32_t MIPFILTER = 1;
    static constexpr uint32_t DECODE_EXT = 0;
    static constexpr uint32_t SKIP_DECODE_EXT = 1;
    static constexpr uint32_t FULL = 0;
    static constexpr uint32_t HIGH = 1;
    static constexpr uint32_t MED = 2;
    static constexpr uint32_t LOW = 3;
    static constexpr uint32_t RATIO21 = 0;
    static constexpr uint32_t RATIO41 = 1;
    static constexpr uint32_t RATIO61 = 2;
    static constexpr uint32_t RATIO81 = 3;
    static constexpr uint32_t RATIO101 = 4;
    static constexpr uint32_t RATIO121 = 5;
    static constexpr uint32_t RATIO141 = 6;
    static constexpr uint32_t RATIO161 = 7;
    static constexpr uint32_t STD_FILTER = 0;
    static constexpr uint32_t COMPARISON = 1;
    static constexpr uint32_t MINIMUM = 2;
    static constexpr uint32_t MAXIMUM = 3;
    uint32_t AnisotropicAlgorithm = 0;
    float TextureLODBias = 0.0f;
    uint32_t MinModeFilter = 0;
    uint32_t MagModeFilter = 0;
    uint32_t MipModeFilter = 0;
    uint32_t CoarseLODQualityMode = 0;
    uint32_t LODPreClampMode = 0;
    uint32_t TextureBorderColorMode = 0;
    bool CPSLODCompensationEnable = false;
    bool SamplerDisable = false;
    uint32_t CubeSurfaceControlMode = 0;
    uint32_t ShadowFunction = 0;
    uint32_t ChromaKeyMode = 0;
    uint32_t ChromaKeyIndex = 0;
    bool ChromaKeyEnable = false;
    float MaxLOD = 0.0f;
    float MinLOD = 0.0f;
    uint32_t LODClampMagnificationMode = 0;
    uint32_t SRGBDECODE = 0;
    uint32_t ReturnFilterWeightforNullTexels = 0;
    uint32_t ReturnFilterWeightforBorderTexels = 0;
    bool Forcegather4Behavior = false;
    uint64_t BorderColorPointer = 0;
    uint32_t TCZAddressControlMode = 0;
    uint32_t TCYAddressControlMode = 0;
    uint32_t TCXAddressControlMode = 0;
    bool ReductionTypeEnable = false;
    bool NonnormalizedCoordinateEnable = false;
    uint32_t TrilinearFilterQuality = 0;
    bool RAddressMinFilterRoundingEnable = false;
    bool RAddressMagFilterRoundingEnable = false;
    bool VAddressMinFilterRoundingEnable = false;
    bool VAddressMagFilterRoundingEnable = false;
    bool UAddressMinFilterRoundingEnable = false;
    bool UAddressMagFilterRoundingEnable = false;
    uint32_t MaximumAnisotropy = 0;
    uint32_t ReductionType = 0;
    bool AllowLowQualityLODCalculation = false;
    bool LowQualityFilter = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(AnisotropicAlgorithm, 0, 0));
        dw[0] |= uint32_t(detail::sf(TextureLODBias, 1, 13, 8));
        dw[0] |= uint32_t(detail::u(MinModeFilter, 14, 16));
        dw[0] |= uint32_t(detail::u(MagModeFilter, 17, 19));
        dw[0] |= uint32_t(detail::u(MipModeFilter, 20, 21));
        dw[0] |= uint32_t(detail::u(CoarseLODQualityMode, 22, 26));
        dw[0] |= uint32_t(detail::u(LODPreClampMode, 27, 28));
        dw[0] |= uint32_t(detail::u(TextureBorderColorMode, 29, 29));
        dw[0] |= uint32_t(detail::u(CPSLODCompensationEnable, 30, 30));
        dw[0] |= uint32_t(detail::u(SamplerDisable, 31, 31));
        dw[1] |= uint32_t(detail::u(CubeSurfaceControlMode, 0, 0));
        dw[1] |= uint32_t(detail::u(ShadowFunction, 1, 3));
        dw[1] |= uint32_t(detail::u(ChromaKeyMode, 4, 4));
        dw[1] |= uint32_t(detail::u(ChromaKeyIndex, 5, 6));
        dw[1] |= uint32_t(detail::u(ChromaKeyEnable, 7, 7));
        dw[1] |= uint32_t(detail::uf(MaxLOD, 8, 19, 8));
        dw[1] |= uint32_t(detail::uf(MinLOD, 20, 31, 8));
        dw[2] |= uint32_t(detail::u(LODClampMagnificationMode, 0, 0));
        dw[2] |= uint32_t(detail::u(SRGBDECODE, 1, 1));
        dw[2] |= uint32_t(detail::u(ReturnFilterWeightforNullTexels, 2, 2));
        dw[2] |= uint32_t(detail::u(ReturnFilterWeightforBorderTexels, 3, 3));
        dw[2] |= uint32_t(detail::u(Forcegather4Behavior, 5, 5));
        dw[2] |= uint32_t(detail::a(BorderColorPointer, 6, 31));
        dw[3] |= uint32_t(detail::u(TCZAddressControlMode, 0, 2));
        dw[3] |= uint32_t(detail::u(TCYAddressControlMode, 3, 5));
        dw[3] |= uint32_t(detail::u(TCXAddressControlMode, 6, 8));
        dw[3] |= uint32_t(detail::u(ReductionTypeEnable, 9, 9));
        dw[3] |= uint32_t(detail::u(NonnormalizedCoordinateEnable, 10, 10));
        dw[3] |= uint32_t(detail::u(TrilinearFilterQuality, 11, 12));
        dw[3] |= uint32_t(detail::u(RAddressMinFilterRoundingEnable, 13, 13));
        dw[3] |= uint32_t(detail::u(RAddressMagFilterRoundingEnable, 14, 14));
        dw[3] |= uint32_t(detail::u(VAddressMinFilterRoundingEnable, 15, 15));
        dw[3] |= uint32_t(detail::u(VAddressMagFilterRoundingEnable, 16, 16));
        dw[3] |= uint32_t(detail::u(UAddressMinFilterRoundingEnable, 17, 17));
        dw[3] |= uint32_t(detail::u(UAddressMagFilterRoundingEnable, 18, 18));
        dw[3] |= uint32_t(detail::u(MaximumAnisotropy, 19, 21));
        dw[3] |= uint32_t(detail::u(ReductionType, 22, 23));
        dw[3] |= uint32_t(detail::u(AllowLowQualityLODCalculation, 24, 24));
        dw[3] |= uint32_t(detail::u(LowQualityFilter, 26, 26));
    }
};

// struct SAMPLER_BORDER_COLOR_STATE (gen80.xml)
struct SAMPLER_BORDER_COLOR_STATE {
    static constexpr uint32_t kLength = 4;
    float BorderColorFloatRed = 0.0f;
    uint32_t BorderColor32bitRed = 0;
    float BorderColorFloatGreen = 0.0f;
    uint32_t BorderColor32bitGreen = 0;
    float BorderColorFloatBlue = 0.0f;
    uint32_t BorderColor32bitBlue = 0;
    float BorderColorFloatAlpha = 0.0f;
    uint32_t BorderColor32bitAlpha = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::f(BorderColorFloatRed, 0));
        dw[0] |= uint32_t(detail::u(BorderColor32bitRed, 0, 31));
        dw[1] |= uint32_t(detail::f(BorderColorFloatGreen, 0));
        dw[1] |= uint32_t(detail::u(BorderColor32bitGreen, 0, 31));
        dw[2] |= uint32_t(detail::f(BorderColorFloatBlue, 0));
        dw[2] |= uint32_t(detail::u(BorderColor32bitBlue, 0, 31));
        dw[3] |= uint32_t(detail::f(BorderColorFloatAlpha, 0));
        dw[3] |= uint32_t(detail::u(BorderColor32bitAlpha, 0, 31));
    }
};

// struct BINDING_TABLE_STATE (gen80.xml)
struct BINDING_TABLE_STATE {
    static constexpr uint32_t kLength = 1;
    uint64_t SurfaceStatePointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::a(SurfaceStatePointer, 6, 31));
    }
};

// struct SF_CLIP_VIEWPORT (gen80.xml)
struct SF_CLIP_VIEWPORT {
    static constexpr uint32_t kLength = 16;
    float ViewportMatrixElementm00 = 0.0f;
    float ViewportMatrixElementm11 = 0.0f;
    float ViewportMatrixElementm22 = 0.0f;
    float ViewportMatrixElementm30 = 0.0f;
    float ViewportMatrixElementm31 = 0.0f;
    float ViewportMatrixElementm32 = 0.0f;
    float XMinClipGuardband = 0.0f;
    float XMaxClipGuardband = 0.0f;
    float YMinClipGuardband = 0.0f;
    float YMaxClipGuardband = 0.0f;
    float XMinViewPort = 0.0f;
    float XMaxViewPort = 0.0f;
    float YMinViewPort = 0.0f;
    float YMaxViewPort = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::f(ViewportMatrixElementm00, 0));
        dw[1] |= uint32_t(detail::f(ViewportMatrixElementm11, 0));
        dw[2] |= uint32_t(detail::f(ViewportMatrixElementm22, 0));
        dw[3] |= uint32_t(detail::f(ViewportMatrixElementm30, 0));
        dw[4] |= uint32_t(detail::f(ViewportMatrixElementm31, 0));
        dw[5] |= uint32_t(detail::f(ViewportMatrixElementm32, 0));
        dw[8] |= uint32_t(detail::f(XMinClipGuardband, 0));
        dw[9] |= uint32_t(detail::f(XMaxClipGuardband, 0));
        dw[10] |= uint32_t(detail::f(YMinClipGuardband, 0));
        dw[11] |= uint32_t(detail::f(YMaxClipGuardband, 0));
        dw[12] |= uint32_t(detail::f(XMinViewPort, 0));
        dw[13] |= uint32_t(detail::f(XMaxViewPort, 0));
        dw[14] |= uint32_t(detail::f(YMinViewPort, 0));
        dw[15] |= uint32_t(detail::f(YMaxViewPort, 0));
    }
};

// struct CC_VIEWPORT (gen40.xml)
struct CC_VIEWPORT {
    static constexpr uint32_t kLength = 2;
    float MinimumDepth = 0.0f;
    float MaximumDepth = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::f(MinimumDepth, 0));
        dw[1] |= uint32_t(detail::f(MaximumDepth, 0));
    }
};

// struct SCISSOR_RECT (gen40.xml)
struct SCISSOR_RECT {
    static constexpr uint32_t kLength = 2;
    uint32_t ScissorRectangleXMin = 0;
    uint32_t ScissorRectangleYMin = 0;
    uint32_t ScissorRectangleXMax = 0;
    uint32_t ScissorRectangleYMax = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(ScissorRectangleXMin, 0, 15));
        dw[0] |= uint32_t(detail::u(ScissorRectangleYMin, 16, 31));
        dw[1] |= uint32_t(detail::u(ScissorRectangleXMax, 0, 15));
        dw[1] |= uint32_t(detail::u(ScissorRectangleYMax, 16, 31));
    }
};

// struct BLEND_STATE_ENTRY (gen80.xml)
struct BLEND_STATE_ENTRY {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t COLORCLAMP_UNORM = 0;
    static constexpr uint32_t COLORCLAMP_SNORM = 1;
    static constexpr uint32_t COLORCLAMP_RTFORMAT = 2;
    bool WriteDisableBlue = false;
    bool WriteDisableGreen = false;
    bool WriteDisableRed = false;
    bool WriteDisableAlpha = false;
    uint32_t AlphaBlendFunction = 0;
    uint32_t DestinationAlphaBlendFactor = 0;
    uint32_t SourceAlphaBlendFactor = 0;
    uint32_t ColorBlendFunction = 0;
    uint32_t DestinationBlendFactor = 0;
    uint32_t SourceBlendFactor = 0;
    bool ColorBufferBlendEnable = false;
    bool PostBlendColorClampEnable = false;
    bool PreBlendColorClampEnable = false;
    uint32_t ColorClampRange = 0;
    bool PreBlendSourceOnlyClampEnable = false;
    uint32_t LogicOpFunction = 0;
    bool LogicOpEnable = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(WriteDisableBlue, 0, 0));
        dw[0] |= uint32_t(detail::u(WriteDisableGreen, 1, 1));
        dw[0] |= uint32_t(detail::u(WriteDisableRed, 2, 2));
        dw[0] |= uint32_t(detail::u(WriteDisableAlpha, 3, 3));
        dw[0] |= uint32_t(detail::u(AlphaBlendFunction, 5, 7));
        dw[0] |= uint32_t(detail::u(DestinationAlphaBlendFactor, 8, 12));
        dw[0] |= uint32_t(detail::u(SourceAlphaBlendFactor, 13, 17));
        dw[0] |= uint32_t(detail::u(ColorBlendFunction, 18, 20));
        dw[0] |= uint32_t(detail::u(DestinationBlendFactor, 21, 25));
        dw[0] |= uint32_t(detail::u(SourceBlendFactor, 26, 30));
        dw[0] |= uint32_t(detail::u(ColorBufferBlendEnable, 31, 31));
        dw[1] |= uint32_t(detail::u(PostBlendColorClampEnable, 0, 0));
        dw[1] |= uint32_t(detail::u(PreBlendColorClampEnable, 1, 1));
        dw[1] |= uint32_t(detail::u(ColorClampRange, 2, 3));
        dw[1] |= uint32_t(detail::u(PreBlendSourceOnlyClampEnable, 4, 4));
        dw[1] |= uint32_t(detail::u(LogicOpFunction, 27, 30));
        dw[1] |= uint32_t(detail::u(LogicOpEnable, 31, 31));
    }
};

// struct BLEND_STATE (gen80.xml)
struct BLEND_STATE {
    static constexpr uint32_t kLength = 1;
    uint32_t YDitherOffset = 0;
    uint32_t XDitherOffset = 0;
    bool ColorDitherEnable = false;
    uint32_t AlphaTestFunction = 0;
    bool AlphaTestEnable = false;
    bool AlphaToCoverageDitherEnable = false;
    bool AlphaToOneEnable = false;
    bool IndependentAlphaBlendEnable = false;
    bool AlphaToCoverageEnable = false;
    // variable length: 64-bit elements from dword 1 bit 0, appended by the caller:
    //   Entry (bits 0..63, BLEND_STATE_ENTRY)
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(YDitherOffset, 19, 20));
        dw[0] |= uint32_t(detail::u(XDitherOffset, 21, 22));
        dw[0] |= uint32_t(detail::u(ColorDitherEnable, 23, 23));
        dw[0] |= uint32_t(detail::u(AlphaTestFunction, 24, 26));
        dw[0] |= uint32_t(detail::u(AlphaTestEnable, 27, 27));
        dw[0] |= uint32_t(detail::u(AlphaToCoverageDitherEnable, 28, 28));
        dw[0] |= uint32_t(detail::u(AlphaToOneEnable, 29, 29));
        dw[0] |= uint32_t(detail::u(IndependentAlphaBlendEnable, 30, 30));
        dw[0] |= uint32_t(detail::u(AlphaToCoverageEnable, 31, 31));
    }
};

// struct COLOR_CALC_STATE (gen90.xml)
struct COLOR_CALC_STATE {
    static constexpr uint32_t kLength = 6;
    static constexpr uint32_t ALPHATEST_UNORM8 = 0;
    static constexpr uint32_t ALPHATEST_FLOAT32 = 1;
    uint32_t AlphaTestFormat = 0;
    bool RoundDisableFunctionDisable = false;
    uint32_t AlphaReferenceValueAsUNORM8 = 0;
    float AlphaReferenceValueAsFLOAT32 = 0.0f;
    float BlendConstantColorRed = 0.0f;
    float BlendConstantColorGreen = 0.0f;
    float BlendConstantColorBlue = 0.0f;
    float BlendConstantColorAlpha = 0.0f;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(AlphaTestFormat, 0, 0));
        dw[0] |= uint32_t(detail::u(RoundDisableFunctionDisable, 15, 15));
        dw[1] |= uint32_t(detail::u(AlphaReferenceValueAsUNORM8, 0, 31));
        dw[1] |= uint32_t(detail::f(AlphaReferenceValueAsFLOAT32, 0));
        dw[2] |= uint32_t(detail::f(BlendConstantColorRed, 0));
        dw[3] |= uint32_t(detail::f(BlendConstantColorGreen, 0));
        dw[4] |= uint32_t(detail::f(BlendConstantColorBlue, 0));
        dw[5] |= uint32_t(detail::f(BlendConstantColorAlpha, 0));
    }
};

// struct INTERFACE_DESCRIPTOR_DATA (xe2.xml)
struct INTERFACE_DESCRIPTOR_DATA {
    static constexpr uint32_t kLength = 8;
    static constexpr uint32_t IEEE754 = 0;
    static constexpr uint32_t Alternate = 1;
    static constexpr uint32_t Ftz = 0;
    static constexpr uint32_t SetByKernel = 1;
    static constexpr uint32_t Nosamplersused = 0;
    static constexpr uint32_t Between1and4samplersused = 1;
    static constexpr uint32_t Between5and8samplersused = 2;
    static constexpr uint32_t Between9and12samplersused = 3;
    static constexpr uint32_t Between13and16samplersused = 4;
    static constexpr uint32_t Encodes0K = 0;
    static constexpr uint32_t Encodes1K = 1;
    static constexpr uint32_t Encodes2K = 2;
    static constexpr uint32_t Encodes4K = 3;
    static constexpr uint32_t Encodes8K = 4;
    static constexpr uint32_t Encodes16K = 5;
    static constexpr uint32_t Encodes32K = 6;
    static constexpr uint32_t Encodes64K = 7;
    static constexpr uint32_t Encodes96K = 10;
    static constexpr uint32_t Encodes128K = 11;
    static constexpr uint32_t Encodes192K = 12;
    static constexpr uint32_t Encodes256K = 13;
    static constexpr uint32_t Encodes384K = 14;
    static constexpr uint32_t RTNE = 0;
    static constexpr uint32_t RU = 1;
    static constexpr uint32_t RD = 2;
    static constexpr uint32_t RTZ = 3;
    static constexpr uint32_t TGsize8 = 0;
    static constexpr uint32_t TGsize4 = 1;
    static constexpr uint32_t TGsize2 = 2;
    static constexpr uint32_t TGsize1 = 3;
    static constexpr uint32_t BARRIER_SIZE_NONE = 0;
    static constexpr uint32_t BARRIER_SIZE_B1 = 1;
    static constexpr uint32_t BARRIER_SIZE_B2 = 2;
    static constexpr uint32_t BARRIER_SIZE_B4 = 3;
    static constexpr uint32_t BARRIER_SIZE_B8 = 4;
    static constexpr uint32_t BARRIER_SIZE_B16 = 5;
    static constexpr uint32_t BARRIER_SIZE_B24 = 6;
    static constexpr uint32_t BARRIER_SIZE_B32 = 7;
    uint64_t KernelStartPointer = 0;
    bool SoftwareExceptionEnable = false;
    bool IllegalOpcodeExceptionEnable = false;
    uint32_t FloatingPointMode = 0;
    bool SingleProgramFlow = false;
    uint32_t DenormMode = 0;
    bool ThreadPreemption = false;
    uint32_t SamplerCount = 0;
    uint64_t SamplerStatePointer = 0;
    uint32_t BindingTableEntryCount = 0;
    uint64_t BindingTablePointer = 0;
    uint32_t NumberofThreadsinGPGPUThreadGroup = 0;
    bool Threadgroupforwardprogressguarantee = false;
    uint32_t SharedLocalMemorySize = 0;
    uint32_t RoundingMode = 0;
    uint32_t ThreadGroupDispatchSize = 0;
    uint32_t NumberOfBarriers = 0;
    uint32_t BTDMode = 0;
    uint32_t PreferredSLMAllocationSize = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::a(KernelStartPointer, 6, 31));
        dw[2] |= uint32_t(detail::u(SoftwareExceptionEnable, 7, 7));
        dw[2] |= uint32_t(detail::u(IllegalOpcodeExceptionEnable, 13, 13));
        dw[2] |= uint32_t(detail::u(FloatingPointMode, 16, 16));
        dw[2] |= uint32_t(detail::u(SingleProgramFlow, 18, 18));
        dw[2] |= uint32_t(detail::u(DenormMode, 19, 19));
        dw[2] |= uint32_t(detail::u(ThreadPreemption, 20, 20));
        dw[3] |= uint32_t(detail::u(SamplerCount, 2, 4));
        dw[3] |= uint32_t(detail::a(SamplerStatePointer, 5, 31));
        dw[4] |= uint32_t(detail::u(BindingTableEntryCount, 0, 4));
        dw[4] |= uint32_t(detail::a(BindingTablePointer, 5, 20));
        dw[5] |= uint32_t(detail::u(NumberofThreadsinGPGPUThreadGroup, 0, 9));
        dw[5] |= uint32_t(detail::u(Threadgroupforwardprogressguarantee, 13, 13));
        dw[5] |= uint32_t(detail::u(SharedLocalMemorySize, 16, 20));
        dw[5] |= uint32_t(detail::u(RoundingMode, 22, 23));
        dw[5] |= uint32_t(detail::u(ThreadGroupDispatchSize, 26, 27));
        dw[5] |= uint32_t(detail::u(NumberOfBarriers, 28, 30));
        dw[5] |= uint32_t(detail::u(BTDMode, 31, 31));
        dw[7] |= uint32_t(detail::u(PreferredSLMAllocationSize, 0, 3));
    }
};

// register L3SQCREG5 (gen125.xml)
struct L3SQCREG5 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0xb158;
    uint32_t L3CachePartialWriteMergeTimerInitialValue = 0;
    uint32_t CompressiblePartialWriteMergeEnable = 0;
    uint32_t CoherentPartialWriteMergeEnable = 0;
    uint32_t CrossTilePartialWriteMergeEnable = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(L3CachePartialWriteMergeTimerInitialValue, 0, 9));
        dw[0] |= uint32_t(detail::u(CompressiblePartialWriteMergeEnable, 21, 21));
        dw[0] |= uint32_t(detail::u(CoherentPartialWriteMergeEnable, 22, 22));
        dw[0] |= uint32_t(detail::u(CrossTilePartialWriteMergeEnable, 23, 23));
    }
};

// register CACHE_MODE_0 (xe2.xml)
struct CACHE_MODE_0 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x7000;
    bool HierarchicalZRAWStallOptimizationDisable = false;
    bool HierarchicalZDisable = false;
    bool LateZAllocDisable = false;
    bool MsaaFastClearEnabled = false;
    bool DepthRelatedCachePipelinedFlushDisable = false;
    bool SamplerL2TLBPrefetchEnable = false;
    uint32_t RCZPMANotPromotedAllocationstalloptimizationDisableduetochangeindepthparameters = 0;
    bool DisableRepackingforCompression = false;
    bool HierarchicalZRAWStallOptimizationDisableMask = false;
    bool HierarchicalZDisableMask = false;
    bool LateZAllocDisableMask = false;
    bool MsaaFastClearEnabledMask = false;
    bool DepthRelatedCachePipelinedFlushDisableMask = false;
    bool SamplerL2TLBPrefetchEnableMask = false;
    bool RCZPMANotPromotedAllocationstalloptimizationDisableduetochangeindepthparametersMask = false;
    bool DisableRepackingforCompressionMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(HierarchicalZRAWStallOptimizationDisable, 2, 2));
        dw[0] |= uint32_t(detail::u(HierarchicalZDisable, 3, 3));
        dw[0] |= uint32_t(detail::u(LateZAllocDisable, 4, 4));
        dw[0] |= uint32_t(detail::u(MsaaFastClearEnabled, 5, 5));
        dw[0] |= uint32_t(detail::u(DepthRelatedCachePipelinedFlushDisable, 8, 8));
        dw[0] |= uint32_t(detail::u(SamplerL2TLBPrefetchEnable, 9, 9));
        dw[0] |= uint32_t(detail::u(RCZPMANotPromotedAllocationstalloptimizationDisableduetochangeindepthparameters, 10, 10));
        dw[0] |= uint32_t(detail::u(DisableRepackingforCompression, 15, 15));
        dw[0] |= uint32_t(detail::u(HierarchicalZRAWStallOptimizationDisableMask, 18, 18));
        dw[0] |= uint32_t(detail::u(HierarchicalZDisableMask, 19, 19));
        dw[0] |= uint32_t(detail::u(LateZAllocDisableMask, 20, 20));
        dw[0] |= uint32_t(detail::u(MsaaFastClearEnabledMask, 21, 21));
        dw[0] |= uint32_t(detail::u(DepthRelatedCachePipelinedFlushDisableMask, 24, 24));
        dw[0] |= uint32_t(detail::u(SamplerL2TLBPrefetchEnableMask, 25, 25));
        dw[0] |= uint32_t(detail::u(RCZPMANotPromotedAllocationstalloptimizationDisableduetochangeindepthparametersMask, 26, 26));
        dw[0] |= uint32_t(detail::u(DisableRepackingforCompressionMask, 31, 31));
    }
};

// register CACHE_MODE_1 (gen110.xml)
struct CACHE_MODE_1 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x7004;
    bool PartialResolveDisableInVC = false;
    bool RCZPMAPromoted2NotPromotedAllocationstalloptimizationDisable = false;
    bool MCSCacheDisable = false;
    bool MSCRAWHazardAvoidanceBit = false;
    uint32_t NPEarlyZFailsDisable = 0;
    bool BlendOptimizationFixDisable = false;
    bool ColorCompressionDisable = false;
    bool PartialResolveDisableInVCMask = false;
    bool RCZPMAPromoted2NotPromotedAllocationstalloptimizationDisableMask = false;
    bool MCSCacheDisableMask = false;
    bool MSCRAWHazardAvoidanceBitMask = false;
    bool NPEarlyZFailsDisableMask = false;
    bool BlendOptimizationFixDisableMask = false;
    bool ColorCompressionDisableMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(PartialResolveDisableInVC, 1, 1));
        dw[0] |= uint32_t(detail::u(RCZPMAPromoted2NotPromotedAllocationstalloptimizationDisable, 3, 3));
        dw[0] |= uint32_t(detail::u(MCSCacheDisable, 5, 5));
        dw[0] |= uint32_t(detail::u(MSCRAWHazardAvoidanceBit, 9, 9));
        dw[0] |= uint32_t(detail::u(NPEarlyZFailsDisable, 13, 13));
        dw[0] |= uint32_t(detail::u(BlendOptimizationFixDisable, 14, 14));
        dw[0] |= uint32_t(detail::u(ColorCompressionDisable, 15, 15));
        dw[0] |= uint32_t(detail::u(PartialResolveDisableInVCMask, 17, 17));
        dw[0] |= uint32_t(detail::u(RCZPMAPromoted2NotPromotedAllocationstalloptimizationDisableMask, 19, 19));
        dw[0] |= uint32_t(detail::u(MCSCacheDisableMask, 21, 21));
        dw[0] |= uint32_t(detail::u(MSCRAWHazardAvoidanceBitMask, 25, 25));
        dw[0] |= uint32_t(detail::u(NPEarlyZFailsDisableMask, 29, 29));
        dw[0] |= uint32_t(detail::u(BlendOptimizationFixDisableMask, 30, 30));
        dw[0] |= uint32_t(detail::u(ColorCompressionDisableMask, 31, 31));
    }
};

// register CS_CHICKEN1 (xe2.xml)
struct CS_CHICKEN1 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x2580;
    static constexpr uint32_t MidthreadPreemption = 0;
    static constexpr uint32_t ThreadGroupPreemption = 1;
    static constexpr uint32_t CommandLevelPreemption = 2;
    uint32_t MediaAndGPGPUPreemptionControl = 0;
    bool DisablePreemptionandHighPriorityPausingdueto3DPRIMITIVECommand = false;
    uint32_t MediaAndGPGPUPreemptionControlMask = 0;
    bool DisablePreemptionandHighPriorityPausingdueto3DPRIMITIVECommandMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(MediaAndGPGPUPreemptionControl, 1, 2));
        dw[0] |= uint32_t(detail::u(DisablePreemptionandHighPriorityPausingdueto3DPRIMITIVECommand, 10, 10));
        dw[0] |= uint32_t(detail::u(MediaAndGPGPUPreemptionControlMask, 17, 18));
        dw[0] |= uint32_t(detail::u(DisablePreemptionandHighPriorityPausingdueto3DPRIMITIVECommandMask, 26, 26));
    }
};

// register CS_DEBUG_MODE2 (gen90.xml)
struct CS_DEBUG_MODE2 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x20d8;
    bool _3DRenderingInstructionDisable = false;
    bool MediaInstructionDisable = false;
    bool CONSTANT_BUFFERAddressOffsetDisable = false;
    bool DisableGatheratSetShader = false;
    bool _3DRenderingInstructionDisableMask = false;
    bool MediaInstructionDisableMask = false;
    bool CONSTANT_BUFFERAddressOffsetDisableMask = false;
    bool DisableGatheratSetShaderMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(_3DRenderingInstructionDisable, 0, 0));
        dw[0] |= uint32_t(detail::u(MediaInstructionDisable, 1, 1));
        dw[0] |= uint32_t(detail::u(CONSTANT_BUFFERAddressOffsetDisable, 4, 4));
        dw[0] |= uint32_t(detail::u(DisableGatheratSetShader, 7, 7));
        dw[0] |= uint32_t(detail::u(_3DRenderingInstructionDisableMask, 16, 16));
        dw[0] |= uint32_t(detail::u(MediaInstructionDisableMask, 17, 17));
        dw[0] |= uint32_t(detail::u(CONSTANT_BUFFERAddressOffsetDisableMask, 20, 20));
        dw[0] |= uint32_t(detail::u(DisableGatheratSetShaderMask, 23, 23));
    }
};

// register COMMON_SLICE_CHICKEN1 (gen125.xml)
struct COMMON_SLICE_CHICKEN1 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x7010;
    bool HIZPlaneOptimizationdisablebit = false;
    bool HIZPlaneOptimizationdisablebitMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(HIZPlaneOptimizationdisablebit, 9, 9));
        dw[0] |= uint32_t(detail::u(HIZPlaneOptimizationdisablebitMask, 25, 25));
    }
};

// register COMMON_SLICE_CHICKEN3 (gen110.xml)
struct COMMON_SLICE_CHICKEN3 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x7304;
    uint32_t PSThreadPanicDispatch = 0;
    bool StateCachePerfFixDisabled = false;
    uint32_t PSThreadPanicDispatchMask = 0;
    bool StateCachePerfFixDisabledMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(PSThreadPanicDispatch, 6, 7));
        dw[0] |= uint32_t(detail::u(StateCachePerfFixDisabled, 13, 13));
        dw[0] |= uint32_t(detail::u(PSThreadPanicDispatchMask, 22, 23));
        dw[0] |= uint32_t(detail::u(StateCachePerfFixDisabledMask, 29, 29));
    }
};

// register COMMON_SLICE_CHICKEN4 (gen110.xml)
struct COMMON_SLICE_CHICKEN4 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x7300;
    bool EnableHardwareFilteringinWM = false;
    bool EnableHardwareFilteringinWMMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(EnableHardwareFilteringinWM, 5, 5));
        dw[0] |= uint32_t(detail::u(EnableHardwareFilteringinWMMask, 21, 21));
    }
};

// register HIZ_CHICKEN (gen120.xml)
struct HIZ_CHICKEN {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x7018;
    bool HZDepthTestLEGEOptimizationDisable = false;
    bool HZDepthTestLEGEOptimizationDisableMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(HZDepthTestLEGEOptimizationDisable, 13, 13));
        dw[0] |= uint32_t(detail::u(HZDepthTestLEGEOptimizationDisableMask, 29, 29));
    }
};

// register HALF_SLICE_CHICKEN7 (gen110.xml)
struct HALF_SLICE_CHICKEN7 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0xe194;
    bool EnabledTexelOffsetPrecisionFix = false;
    bool EnabledTexelOffsetPrecisionFixMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(EnabledTexelOffsetPrecisionFix, 1, 1));
        dw[0] |= uint32_t(detail::u(EnabledTexelOffsetPrecisionFixMask, 17, 17));
    }
};

// register SLICE_COMMON_ECO_CHICKEN1 (gen110.xml)
struct SLICE_COMMON_ECO_CHICKEN1 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x731c;
    bool StateCacheRedirectToCSSectionEnable = false;
    bool StateCacheRedirectToCSSectionEnableMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(StateCacheRedirectToCSSectionEnable, 11, 11));
        dw[0] |= uint32_t(detail::u(StateCacheRedirectToCSSectionEnableMask, 27, 27));
    }
};

// register CHICKEN_RASTER_1 (gen125.xml)
struct CHICKEN_RASTER_1 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x6204;
    bool AALineQualityFix = false;
    bool AALineQualityFixMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(AALineQualityFix, 5, 5));
        dw[0] |= uint32_t(detail::u(AALineQualityFixMask, 21, 21));
    }
};

// register CHICKEN_RASTER_2 (gen125.xml)
struct CHICKEN_RASTER_2 {
    static constexpr uint32_t kLength = 1;
    static constexpr uint32_t kNum = 0x6208;
    bool TBIMRBatchSizeOverride = false;
    bool TBIMROpenBatchEnable = false;
    bool TBIMRFastClip = false;
    bool TBIMRBatchSizeOverrideMask = false;
    bool TBIMROpenBatchEnableMask = false;
    bool TBIMRFastClipMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(TBIMRBatchSizeOverride, 1, 1));
        dw[0] |= uint32_t(detail::u(TBIMROpenBatchEnable, 4, 4));
        dw[0] |= uint32_t(detail::u(TBIMRFastClip, 5, 5));
        dw[0] |= uint32_t(detail::u(TBIMRBatchSizeOverrideMask, 17, 17));
        dw[0] |= uint32_t(detail::u(TBIMROpenBatchEnableMask, 20, 20));
        dw[0] |= uint32_t(detail::u(TBIMRFastClipMask, 21, 21));
    }
};

// register CL_INVOCATION_COUNT (gen70.xml)
struct CL_INVOCATION_COUNT {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kNum = 0x2338;
    uint64_t CLInvocationCountReport = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        detail::put2(dw + 0, detail::u(CLInvocationCountReport, 0, 63));
    }
};

// register CL_PRIMITIVES_COUNT (gen70.xml)
struct CL_PRIMITIVES_COUNT {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kNum = 0x2340;
    uint64_t CLPrimitivesCountReport = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        detail::put2(dw + 0, detail::u(CLPrimitivesCountReport, 0, 63));
    }
};

// register PS_INVOCATION_COUNT (gen70.xml)
struct PS_INVOCATION_COUNT {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kNum = 0x2348;
    uint64_t PSInvocationCountReport = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        detail::put2(dw + 0, detail::u(PSInvocationCountReport, 0, 63));
    }
};

// instruction STATE_COMPUTE_MODE (xe2.xml)
struct STATE_COMPUTE_MODE {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t ZPACTL_Max60 = 0;
    static constexpr uint32_t ZPACTL_Max64 = 1;
    static constexpr uint32_t ZPACTL_Max56 = 2;
    static constexpr uint32_t ZPACTL_Max48 = 3;
    static constexpr uint32_t ZPACTL_Max40 = 4;
    static constexpr uint32_t ZPACTL_Max32 = 5;
    static constexpr uint32_t ZATS_DefertoAsyncComputeThreadLimit = 0;
    static constexpr uint32_t ZATS_Max32 = 1;
    static constexpr uint32_t ZATS_Max40 = 2;
    static constexpr uint32_t ZATS_Max48 = 3;
    static constexpr uint32_t ACTL_Disabled = 0;
    static constexpr uint32_t ACTL_Max2 = 1;
    static constexpr uint32_t ACTL_Max8 = 2;
    static constexpr uint32_t ACTL_Max16 = 3;
    static constexpr uint32_t ACTL_Max24 = 4;
    static constexpr uint32_t ACTL_Max32 = 5;
    static constexpr uint32_t ACTL_Max40 = 6;
    static constexpr uint32_t ACTL_Max48 = 7;
    static constexpr uint32_t MTP_TIMER_VAL_0 = 0;
    static constexpr uint32_t MTP_TIMER_VAL_50 = 1;
    static constexpr uint32_t MTP_TIMER_VAL_100 = 2;
    static constexpr uint32_t MTP_TIMER_VAL_150 = 3;
    static constexpr uint32_t OD_TG_M2 = 0;
    static constexpr uint32_t OD_TG_M4 = 1;
    static constexpr uint32_t OD_TG_M8 = 2;
    static constexpr uint32_t OD_TG_M16 = 3;
    static constexpr uint32_t Regular = 0;
    static constexpr uint32_t Testmode = 1;
    static constexpr uint32_t DrainDataPortMode = 0;
    static constexpr uint32_t FlushDataportL1 = 1;
    static constexpr uint32_t Full = 0;
    static constexpr uint32_t Min = 1;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 5;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 0;
    uint32_t CommandType = 3;
    uint32_t ZPassAsyncComputeThreadLimit = 0;
    uint32_t ZAsyncThrottlesettings = 0;
    uint32_t AsyncComputeThreadLimit = 0;
    uint32_t EUThreadSchedulingModeOverride = 0;
    bool LargeGRFMode = false;
    uint32_t ZPassAsyncComputeThreadLimitMask = 0;
    uint32_t Mask1 = 0;
    uint32_t ZAsyncThrottlesettingsMask = 0;
    uint32_t AsyncComputeThreadLimitMask = 0;
    uint32_t EUThreadSchedulingModeOverrideMask = 0;
    bool LargeGRFModeMask = false;
    uint32_t MidthreadPreemptionDelayTimer = 0;
    uint32_t MidthreadPreemptionOverdispatchThreadgroupcount = 0;
    uint32_t MidthreadPreemptionOverdispatchTestmode = 0;
    uint32_t UAVCoherencyMode = 0;
    uint32_t MemoryallocationforScratchandMidthreadPreemptionbuffers = 0;
    uint32_t MidthreadPreemptionDelayTimerMask = 0;
    uint32_t Mask2 = 0;
    uint32_t MidthreadPreemptionOverdispatchThreadgroupcountMask = 0;
    uint32_t MidthreadPreemptionOverdispatchTestmodeMask = 0;
    uint32_t UAVCoherencyModeMask = 0;
    uint32_t MemoryallocationforScratchandMidthreadPreemptionbuffersMask = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ZPassAsyncComputeThreadLimit, 0, 2));
        dw[1] |= uint32_t(detail::u(ZAsyncThrottlesettings, 3, 4));
        dw[1] |= uint32_t(detail::u(AsyncComputeThreadLimit, 7, 9));
        dw[1] |= uint32_t(detail::u(EUThreadSchedulingModeOverride, 13, 14));
        dw[1] |= uint32_t(detail::u(LargeGRFMode, 15, 15));
        dw[1] |= uint32_t(detail::u(ZPassAsyncComputeThreadLimitMask, 16, 18));
        dw[1] |= uint32_t(detail::u(Mask1, 16, 31));
        dw[1] |= uint32_t(detail::u(ZAsyncThrottlesettingsMask, 19, 20));
        dw[1] |= uint32_t(detail::u(AsyncComputeThreadLimitMask, 23, 25));
        dw[1] |= uint32_t(detail::u(EUThreadSchedulingModeOverrideMask, 29, 30));
        dw[1] |= uint32_t(detail::u(LargeGRFModeMask, 31, 31));
        dw[2] |= uint32_t(detail::u(MidthreadPreemptionDelayTimer, 0, 2));
        dw[2] |= uint32_t(detail::u(MidthreadPreemptionOverdispatchThreadgroupcount, 3, 4));
        dw[2] |= uint32_t(detail::u(MidthreadPreemptionOverdispatchTestmode, 5, 5));
        dw[2] |= uint32_t(detail::u(UAVCoherencyMode, 6, 6));
        dw[2] |= uint32_t(detail::u(MemoryallocationforScratchandMidthreadPreemptionbuffers, 11, 11));
        dw[2] |= uint32_t(detail::u(MidthreadPreemptionDelayTimerMask, 16, 18));
        dw[2] |= uint32_t(detail::u(Mask2, 16, 31));
        dw[2] |= uint32_t(detail::u(MidthreadPreemptionOverdispatchThreadgroupcountMask, 19, 20));
        dw[2] |= uint32_t(detail::u(MidthreadPreemptionOverdispatchTestmodeMask, 21, 21));
        dw[2] |= uint32_t(detail::u(UAVCoherencyModeMask, 22, 22));
        dw[2] |= uint32_t(detail::u(MemoryallocationforScratchandMidthreadPreemptionbuffersMask, 27, 27));
    }
};

// instruction CFE_STATE (xe2.xml)
struct CFE_STATE {
    static constexpr uint32_t kLength = 6;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t StackIDs2048 = 0;
    static constexpr uint32_t StackIDs1024 = 1;
    static constexpr uint32_t StackIDs512 = 2;
    static constexpr uint32_t StackIDs256 = 3;
    static constexpr uint32_t OverDispatchNone = 0;
    static constexpr uint32_t OverDispatchLow = 1;
    static constexpr uint32_t OverDispatchNormal = 2;
    static constexpr uint32_t OverDispatchHigh = 3;
    uint32_t DWordLength = 4;
    uint32_t CFESubOpcodeVariant = 0;
    uint32_t CFESubOpcode = 0;
    uint32_t ComputeCommandOpcode = 2;
    uint32_t Pipeline = 2;
    uint32_t CommandType = 3;
    uint32_t ScratchSpaceBuffer = 0;
    uint32_t StackIDControl = 0;
    bool ComputeDispatchAllwalkerEnable = false;
    bool SingleSliceDispatchCCSMode = false;
    uint32_t OverDispatchControl = 0;
    uint32_t MaximumNumberofThreads = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(CFESubOpcodeVariant, 16, 17));
        dw[0] |= uint32_t(detail::u(CFESubOpcode, 18, 23));
        dw[0] |= uint32_t(detail::u(ComputeCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(Pipeline, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
        dw[3] |= uint32_t(detail::u(StackIDControl, 0, 1));
        dw[3] |= uint32_t(detail::u(ComputeDispatchAllwalkerEnable, 12, 12));
        dw[3] |= uint32_t(detail::u(SingleSliceDispatchCCSMode, 13, 13));
        dw[3] |= uint32_t(detail::u(OverDispatchControl, 14, 15));
        dw[3] |= uint32_t(detail::u(MaximumNumberofThreads, 16, 31));
    }
};

// struct POSTSYNC_DATA (xe2.xml)
struct POSTSYNC_DATA {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t NoWrite = 0;
    static constexpr uint32_t WriteImmediateData = 1;
    static constexpr uint32_t WriteTimestamp = 3;
    uint32_t Operation = 0;
    bool HDCPipelineFlush = false;
    uint32_t MOCS = 0;
    bool SystemMemoryFenceRequest = false;
    bool DataportSubsliceCacheFlush = false;
    uint64_t DestinationAddress = 0;
    uint64_t ImmediateData = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(Operation, 0, 1));
        dw[0] |= uint32_t(detail::u(HDCPipelineFlush, 2, 2));
        dw[0] |= uint32_t(detail::u(MOCS, 4, 10));
        dw[0] |= uint32_t(detail::u(SystemMemoryFenceRequest, 11, 11));
        dw[0] |= uint32_t(detail::u(DataportSubsliceCacheFlush, 12, 12));
        detail::put2(dw + 1, detail::a(DestinationAddress, 0, 63));
        detail::put2(dw + 3, detail::u(ImmediateData, 0, 63));
    }
};

// struct COMPUTE_WALKER_BODY (xe2.xml)
struct COMPUTE_WALKER_BODY {
    static constexpr uint32_t kLength = 39;
    static constexpr uint32_t PartitionX = 1;
    static constexpr uint32_t PartitionY = 2;
    static constexpr uint32_t PartitionZ = 3;
    static constexpr uint32_t Disabled = 0;
    static constexpr uint32_t Enabled = 1;
    static constexpr uint32_t LinearWalk = 0;
    static constexpr uint32_t Yorderwalk = 1;
    static constexpr uint32_t SIMT16 = 1;
    static constexpr uint32_t SIMT32 = 2;
    static constexpr uint32_t Linear = 0;
    static constexpr uint32_t TileY32bpe = 1;
    static constexpr uint32_t TileY64bpe = 2;
    static constexpr uint32_t TileY128bpe = 3;
    static constexpr uint32_t Walk012 = 0;
    static constexpr uint32_t Walk021 = 1;
    static constexpr uint32_t Walk102 = 2;
    static constexpr uint32_t Walk120 = 3;
    static constexpr uint32_t Walk201 = 4;
    static constexpr uint32_t Walk210 = 5;
    static constexpr uint32_t EmitNone = 0;
    static constexpr uint32_t EmitX = 1;
    static constexpr uint32_t EmitXY = 3;
    static constexpr uint32_t EmitXYZ = 7;
    uint32_t IndirectDataLength = 0;
    bool L3prefetchdisable = false;
    uint32_t PartitionDispatchParameter = 0;
    uint32_t PartitionType = 0;
    uint64_t IndirectDataStartAddress = 0;
    uint32_t ComputeDispatchAllwalkerEnable = 0;
    uint32_t DispatchWalkOrder = 0;
    uint32_t MessageSIMD = 0;
    uint32_t TileLayout = 0;
    uint32_t WalkOrder = 0;
    bool EmitInlineParameter = false;
    uint32_t EmitLocal = 0;
    bool GenerateLocalID = false;
    uint32_t SIMDSize = 0;
    uint32_t ExecutionMask = 0;
    uint32_t LocalXMaximum = 0;
    uint32_t LocalYMaximum = 0;
    uint32_t LocalZMaximum = 0;
    uint32_t ThreadGroupIDXDimension = 0;
    uint32_t ThreadGroupIDYDimension = 0;
    uint32_t ThreadGroupIDZDimension = 0;
    uint32_t ThreadGroupIDStartingX = 0;
    uint32_t ThreadGroupIDStartingY = 0;
    uint32_t ThreadGroupIDStartingZ = 0;
    uint32_t PartitionID = 0;
    uint32_t PartitionSize = 0;
    uint32_t PreemptX = 0;
    uint32_t PreemptY = 0;
    uint32_t PreemptZ = 0;
    uint32_t WalkerID = 0;
    uint32_t OverdispatchTGcount = 0;
    INTERFACE_DESCRIPTOR_DATA InterfaceDescriptor{};
    POSTSYNC_DATA PostSync{};
    uint32_t InlineData[8]{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        InterfaceDescriptor.pack(dw + 18);
        PostSync.pack(dw + 26);
        dw[1] |= uint32_t(detail::u(IndirectDataLength, 0, 16));
        dw[1] |= uint32_t(detail::u(L3prefetchdisable, 17, 17));
        dw[1] |= uint32_t(detail::u(PartitionDispatchParameter, 18, 29));
        dw[1] |= uint32_t(detail::u(PartitionType, 30, 31));
        dw[2] |= uint32_t(detail::a(IndirectDataStartAddress, 6, 31));
        dw[3] |= uint32_t(detail::u(ComputeDispatchAllwalkerEnable, 0, 0));
        dw[3] |= uint32_t(detail::u(DispatchWalkOrder, 5, 6));
        dw[3] |= uint32_t(detail::u(MessageSIMD, 17, 18));
        dw[3] |= uint32_t(detail::u(TileLayout, 19, 21));
        dw[3] |= uint32_t(detail::u(WalkOrder, 22, 24));
        dw[3] |= uint32_t(detail::u(EmitInlineParameter, 25, 25));
        dw[3] |= uint32_t(detail::u(EmitLocal, 26, 28));
        dw[3] |= uint32_t(detail::u(GenerateLocalID, 29, 29));
        dw[3] |= uint32_t(detail::u(SIMDSize, 30, 31));
        dw[4] |= uint32_t(detail::u(ExecutionMask, 0, 31));
        dw[5] |= uint32_t(detail::u(LocalXMaximum, 0, 9));
        dw[5] |= uint32_t(detail::u(LocalYMaximum, 10, 19));
        dw[5] |= uint32_t(detail::u(LocalZMaximum, 20, 29));
        dw[6] |= uint32_t(detail::u(ThreadGroupIDXDimension, 0, 31));
        dw[7] |= uint32_t(detail::u(ThreadGroupIDYDimension, 0, 31));
        dw[8] |= uint32_t(detail::u(ThreadGroupIDZDimension, 0, 31));
        dw[9] |= uint32_t(detail::u(ThreadGroupIDStartingX, 0, 31));
        dw[10] |= uint32_t(detail::u(ThreadGroupIDStartingY, 0, 31));
        dw[11] |= uint32_t(detail::u(ThreadGroupIDStartingZ, 0, 31));
        dw[12] |= uint32_t(detail::u(PartitionID, 0, 31));
        dw[13] |= uint32_t(detail::u(PartitionSize, 0, 31));
        dw[14] |= uint32_t(detail::u(PreemptX, 0, 31));
        dw[15] |= uint32_t(detail::u(PreemptY, 0, 31));
        dw[16] |= uint32_t(detail::u(PreemptZ, 0, 31));
        dw[17] |= uint32_t(detail::u(WalkerID, 0, 3));
        dw[17] |= uint32_t(detail::u(OverdispatchTGcount, 8, 23));
        dw[31] |= uint32_t(detail::u(InlineData[0], 0, 31));
        dw[32] |= uint32_t(detail::u(InlineData[1], 0, 31));
        dw[33] |= uint32_t(detail::u(InlineData[2], 0, 31));
        dw[34] |= uint32_t(detail::u(InlineData[3], 0, 31));
        dw[35] |= uint32_t(detail::u(InlineData[4], 0, 31));
        dw[36] |= uint32_t(detail::u(InlineData[5], 0, 31));
        dw[37] |= uint32_t(detail::u(InlineData[6], 0, 31));
        dw[38] |= uint32_t(detail::u(InlineData[7], 0, 31));
    }
};

// instruction COMPUTE_WALKER (xe2.xml)
struct COMPUTE_WALKER {
    static constexpr uint32_t kLength = 40;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 38;
    bool PredicateEnable = false;
    bool WorkloadPartitionEnable = false;
    bool IndirectParameterEnable = false;
    bool SystolicModeEnable = false;
    uint32_t CFESubOpcodeVariant = 0;
    uint32_t CFESubOpcode = 2;
    uint32_t ComputeCommandOpcode = 2;
    uint32_t Pipeline = 2;
    uint32_t CommandType = 3;
    COMPUTE_WALKER_BODY body{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        body.pack(dw + 1);
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(PredicateEnable, 8, 8));
        dw[0] |= uint32_t(detail::u(WorkloadPartitionEnable, 9, 9));
        dw[0] |= uint32_t(detail::u(IndirectParameterEnable, 10, 10));
        dw[0] |= uint32_t(detail::u(SystolicModeEnable, 14, 14));
        dw[0] |= uint32_t(detail::u(CFESubOpcodeVariant, 15, 17));
        dw[0] |= uint32_t(detail::u(CFESubOpcode, 18, 23));
        dw[0] |= uint32_t(detail::u(ComputeCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(Pipeline, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
    }
};

// instruction 3DSTATE_MESH_CONTROL (xe2.xml)
struct T3DSTATE_MESH_CONTROL {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t High = 1;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 119;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t MaximumNumberofThreadGroups = 0;
    bool VPandRTAIndexAutostripEnable = false;
    uint32_t ThreadDispatchPriority = 0;
    bool FusedEUDispatch = false;
    bool StatisticsEnable = false;
    uint32_t MeshShaderEnable = 0;
    uint32_t ScratchSpaceBuffer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(MaximumNumberofThreadGroups, 0, 8));
        dw[1] |= uint32_t(detail::u(VPandRTAIndexAutostripEnable, 27, 27));
        dw[1] |= uint32_t(detail::u(ThreadDispatchPriority, 28, 28));
        dw[1] |= uint32_t(detail::u(FusedEUDispatch, 29, 29));
        dw[1] |= uint32_t(detail::u(StatisticsEnable, 30, 30));
        dw[1] |= uint32_t(detail::u(MeshShaderEnable, 31, 31));
        dw[2] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
    }
};

// instruction 3DSTATE_TASK_CONTROL (gen125.xml)
struct T3DSTATE_TASK_CONTROL {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t High = 1;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 124;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t MaximumNumberofThreadGroups = 0;
    uint32_t ThreadDispatchPriority = 0;
    bool FusedEUDispatch = false;
    bool StatisticsEnable = false;
    uint32_t TaskShaderEnable = 0;
    uint32_t ScratchSpaceBuffer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(MaximumNumberofThreadGroups, 0, 8));
        dw[1] |= uint32_t(detail::u(ThreadDispatchPriority, 28, 28));
        dw[1] |= uint32_t(detail::u(FusedEUDispatch, 29, 29));
        dw[1] |= uint32_t(detail::u(StatisticsEnable, 30, 30));
        dw[1] |= uint32_t(detail::u(TaskShaderEnable, 31, 31));
        dw[2] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
    }
};

// instruction 3DSTATE_URB_ALLOC_VS (gen120.xml)
struct T3DSTATE_URB_ALLOC_VS {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 88;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t VSURBEntryAllocationSize = 0;
    uint32_t VSURBStartingAddressSlice0 = 0;
    uint32_t VSURBStartingAddressSliceN = 0;
    uint32_t VSNumberofURBEntriesSlice0 = 0;
    uint32_t VSNumberofURBEntriesSliceN = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(VSURBEntryAllocationSize, 0, 9));
        dw[1] |= uint32_t(detail::u(VSURBStartingAddressSlice0, 10, 17));
        dw[1] |= uint32_t(detail::u(VSURBStartingAddressSliceN, 21, 28));
        dw[2] |= uint32_t(detail::u(VSNumberofURBEntriesSlice0, 0, 15));
        dw[2] |= uint32_t(detail::u(VSNumberofURBEntriesSliceN, 16, 31));
    }
};

// instruction 3DSTATE_URB_ALLOC_HS (gen120.xml)
struct T3DSTATE_URB_ALLOC_HS {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 89;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t HSURBEntryAllocationSize = 0;
    uint32_t HSURBStartingAddressSlice0 = 0;
    uint32_t HSURBStartingAddressSliceN = 0;
    uint32_t HSNumberofURBEntriesSlice0 = 0;
    uint32_t HSNumberofURBEntriesSliceN = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(HSURBEntryAllocationSize, 0, 9));
        dw[1] |= uint32_t(detail::u(HSURBStartingAddressSlice0, 10, 17));
        dw[1] |= uint32_t(detail::u(HSURBStartingAddressSliceN, 21, 28));
        dw[2] |= uint32_t(detail::u(HSNumberofURBEntriesSlice0, 0, 15));
        dw[2] |= uint32_t(detail::u(HSNumberofURBEntriesSliceN, 16, 31));
    }
};

// instruction 3DSTATE_URB_ALLOC_DS (gen120.xml)
struct T3DSTATE_URB_ALLOC_DS {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 90;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t DSURBEntryAllocationSize = 0;
    uint32_t DSURBStartingAddressSlice0 = 0;
    uint32_t DSURBStartingAddressSliceN = 0;
    uint32_t DSNumberofURBEntriesSlice0 = 0;
    uint32_t DSNumberofURBEntriesSliceN = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DSURBEntryAllocationSize, 0, 9));
        dw[1] |= uint32_t(detail::u(DSURBStartingAddressSlice0, 10, 17));
        dw[1] |= uint32_t(detail::u(DSURBStartingAddressSliceN, 21, 28));
        dw[2] |= uint32_t(detail::u(DSNumberofURBEntriesSlice0, 0, 15));
        dw[2] |= uint32_t(detail::u(DSNumberofURBEntriesSliceN, 16, 31));
    }
};

// instruction 3DSTATE_URB_ALLOC_GS (gen120.xml)
struct T3DSTATE_URB_ALLOC_GS {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 91;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t GSURBEntryAllocationSize = 0;
    uint32_t GSURBStartingAddressSlice0 = 0;
    uint32_t GSURBStartingAddressSliceN = 0;
    uint32_t GSNumberofURBEntriesSlice0 = 0;
    uint32_t GSNumberofURBEntriesSliceN = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(GSURBEntryAllocationSize, 0, 9));
        dw[1] |= uint32_t(detail::u(GSURBStartingAddressSlice0, 10, 17));
        dw[1] |= uint32_t(detail::u(GSURBStartingAddressSliceN, 21, 28));
        dw[2] |= uint32_t(detail::u(GSNumberofURBEntriesSlice0, 0, 15));
        dw[2] |= uint32_t(detail::u(GSNumberofURBEntriesSliceN, 16, 31));
    }
};

// instruction 3DSTATE_URB_ALLOC_MESH (gen125.xml)
struct T3DSTATE_URB_ALLOC_MESH {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 127;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t MESHURBEntryAllocationSize = 0;
    uint32_t MESHURBStartingAddressSlice0 = 0;
    uint32_t MESHURBStartingAddressSliceN = 0;
    uint32_t MESHNumberofURBEntriesSlice0 = 0;
    uint32_t MESHNumberofURBEntriesSliceN = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(MESHURBEntryAllocationSize, 0, 9));
        dw[1] |= uint32_t(detail::u(MESHURBStartingAddressSlice0, 10, 17));
        dw[1] |= uint32_t(detail::u(MESHURBStartingAddressSliceN, 21, 28));
        dw[2] |= uint32_t(detail::u(MESHNumberofURBEntriesSlice0, 0, 15));
        dw[2] |= uint32_t(detail::u(MESHNumberofURBEntriesSliceN, 16, 31));
    }
};

// instruction 3DSTATE_URB_ALLOC_TASK (gen125.xml)
struct T3DSTATE_URB_ALLOC_TASK {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    uint32_t _3DCommandSubOpcode = 128;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t TASKURBEntryAllocationSize = 0;
    uint32_t TASKURBStartingAddressSlice0 = 0;
    uint32_t TASKURBStartingAddressSliceN = 0;
    uint32_t TASKNumberofURBEntriesSlice0 = 0;
    uint32_t TASKNumberofURBEntriesSliceN = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(TASKURBEntryAllocationSize, 0, 9));
        dw[1] |= uint32_t(detail::u(TASKURBStartingAddressSlice0, 10, 17));
        dw[1] |= uint32_t(detail::u(TASKURBStartingAddressSliceN, 21, 28));
        dw[2] |= uint32_t(detail::u(TASKNumberofURBEntriesSlice0, 0, 15));
        dw[2] |= uint32_t(detail::u(TASKNumberofURBEntriesSliceN, 16, 31));
    }
};

// instruction 3DSTATE_BTD (xe2.xml)
struct T3DSTATE_BTD {
    static constexpr uint32_t kLength = 6;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t _64clocks = 0;
    static constexpr uint32_t _128clocks = 1;
    static constexpr uint32_t _192clocks = 2;
    static constexpr uint32_t _256clocks = 3;
    static constexpr uint32_t _512clocks = 4;
    static constexpr uint32_t _1024clocks = 5;
    static constexpr uint32_t _2048clocks = 6;
    static constexpr uint32_t _4096clocks = 7;
    static constexpr uint32_t RAYS_QUERIES_OUTSTANDING_128 = 0;
    static constexpr uint32_t RAYS_QUERIES_OUTSTANDING_256 = 1;
    static constexpr uint32_t RAYS_QUERIES_OUTSTANDING_512 = 2;
    static constexpr uint32_t RAYS_QUERIES_OUTSTANDING_1024 = 3;
    static constexpr uint32_t _2KB = 0;
    static constexpr uint32_t _4KB = 1;
    static constexpr uint32_t _8KB = 2;
    static constexpr uint32_t _16KB = 3;
    static constexpr uint32_t _32KB = 4;
    static constexpr uint32_t _64KB = 5;
    static constexpr uint32_t _128KB = 6;
    uint32_t DWordLength = 4;
    uint32_t _3DCommandSubOpcode = 6;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 0;
    uint32_t CommandType = 3;
    uint32_t DispatchTimeoutCounter = 0;
    uint32_t ControlsthemaximumnumberofoutstandingRayQueriesperSS = 0;
    bool BTDMidthreadpreemption = 1;
    uint32_t PerDSSMemoryBackedBufferSize = 6;
    uint64_t MemoryBackedBufferBasePointer = 0;
    uint32_t ScratchSpaceBuffer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DispatchTimeoutCounter, 0, 2));
        dw[1] |= uint32_t(detail::u(ControlsthemaximumnumberofoutstandingRayQueriesperSS, 7, 8));
        dw[1] |= uint32_t(detail::u(BTDMidthreadpreemption, 31, 31));
        dw[2] |= uint32_t(detail::u(PerDSSMemoryBackedBufferSize, 0, 2));
        detail::put2(dw + 2, detail::a(MemoryBackedBufferBasePointer, 10, 63));
        dw[4] |= uint32_t(detail::u(ScratchSpaceBuffer, 10, 31));
    }
};

// instruction 3DSTATE_CPSIZE_CONTROL_BUFFER (xe2.xml)
struct T3DSTATE_CPSIZE_CONTROL_BUFFER {
    static constexpr uint32_t kLength = 8;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t TILE64 = 1;
    static constexpr uint32_t TILE4 = 3;
    uint32_t DWordLength = 6;
    uint32_t _3DCommandSubOpcode = 131;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t SurfacePitch = 0;
    uint32_t SurfaceType = 0;
    uint64_t SurfaceBaseAddress = 0;
    uint32_t Width = 0;
    uint32_t Height = 0;
    uint32_t MOCS = 0;
    uint32_t MinimumArrayElement = 0;
    uint32_t Depth = 0;
    uint32_t CompressionFormat = 0;
    uint32_t MipTailStartLOD = 0;
    uint32_t TiledMode = 0;
    uint32_t SurfaceQPitch = 0;
    uint32_t SurfLOD = 0;
    uint32_t RenderTargetViewExtent = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(SurfacePitch, 0, 16));
        dw[1] |= uint32_t(detail::u(SurfaceType, 29, 31));
        detail::put2(dw + 2, detail::a(SurfaceBaseAddress, 0, 63));
        dw[4] |= uint32_t(detail::u(Width, 1, 14));
        dw[4] |= uint32_t(detail::u(Height, 17, 30));
        dw[5] |= uint32_t(detail::u(MOCS, 0, 6));
        dw[5] |= uint32_t(detail::u(MinimumArrayElement, 8, 18));
        dw[5] |= uint32_t(detail::u(Depth, 20, 30));
        dw[6] |= uint32_t(detail::u(CompressionFormat, 0, 3));
        dw[6] |= uint32_t(detail::u(MipTailStartLOD, 26, 29));
        dw[6] |= uint32_t(detail::u(TiledMode, 30, 31));
        dw[7] |= uint32_t(detail::u(SurfaceQPitch, 0, 14));
        dw[7] |= uint32_t(detail::u(SurfLOD, 16, 19));
        dw[7] |= uint32_t(detail::u(RenderTargetViewExtent, 21, 31));
    }
};

// instruction 3DSTATE_VFG (gen125.xml)
struct T3DSTATE_VFG {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t BatchLevelGranularity = 0;
    static constexpr uint32_t InstanceLevelGranularity = 1;
    static constexpr uint32_t DrawLevelGranularity = 2;
    static constexpr uint32_t RR_STRICT = 0;
    static constexpr uint32_t RR_FREE = 1;
    uint32_t DWordLength = 2;
    uint32_t _3DCommandSubOpcode = 87;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t DistributionGranularity = 0;
    bool GranularityThresholdDisable = false;
    bool ListCutIndexEnable = false;
    uint32_t DistributionMode = 0;
    uint32_t List1BatchSizeScale = 0;
    uint32_t List2BatchSizeScale = 0;
    uint32_t List3BatchSizeScale = 0;
    uint32_t ListNBatchSizeScale = 0;
    uint32_t StripBatchSizeScale = 0;
    uint32_t PatchBatchSizeScale = 0;
    uint32_t PatchBatchSizeMultiplier = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(DistributionGranularity, 0, 1));
        dw[1] |= uint32_t(detail::u(GranularityThresholdDisable, 2, 2));
        dw[1] |= uint32_t(detail::u(ListCutIndexEnable, 3, 3));
        dw[1] |= uint32_t(detail::u(DistributionMode, 4, 4));
        dw[2] |= uint32_t(detail::u(List1BatchSizeScale, 0, 2));
        dw[2] |= uint32_t(detail::u(List2BatchSizeScale, 8, 10));
        dw[2] |= uint32_t(detail::u(List3BatchSizeScale, 16, 18));
        dw[2] |= uint32_t(detail::u(ListNBatchSizeScale, 24, 26));
        dw[3] |= uint32_t(detail::u(StripBatchSizeScale, 0, 2));
        dw[3] |= uint32_t(detail::u(PatchBatchSizeScale, 8, 10));
        dw[3] |= uint32_t(detail::u(PatchBatchSizeMultiplier, 16, 20));
    }
};

// instruction 3DSTATE_3D_MODE (xe2.xml)
struct T3DSTATE_3D_MODE {
    static constexpr uint32_t kLength = 5;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t NormalMode = 0;
    static constexpr uint32_t Disable = 1;
    static constexpr uint32_t hashing32x32 = 3;
    uint32_t DWordLength = 3;
    uint32_t _3DCommandSubOpcode = 30;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t CrossSliceHashingMode = 0;
    bool _3DScoreboardHashingMode = false;
    bool SubsliceHashingTableEnable = false;
    bool SliceHashingTableEnable = false;
    bool DX10OGLBorderModeforYCRCB = false;
    bool EnableOOOreadsinRCPB = false;
    int32_t CrossSliceHashingModeMask = 0;
    bool _3DScoreboardHashingModeMask = false;
    bool SubsliceHashingTableEnableMask = false;
    bool SliceHashingTableEnableMask = false;
    bool DX10OGLBorderModeforYCRCBMask = false;
    bool EnableOOOreadsinRCPBMask = false;
    uint32_t AMFSMOCS = 0;
    bool StateCacheredirecttoCSsectionenable = false;
    uint32_t AMFSMOCSMask = 0;
    bool StateCacheredirecttoCSsectionenableMask = false;
    bool RCCRHWOOptimizationDisable = false;
    bool RCCRHWOOptimizationDisableMask = false;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(CrossSliceHashingMode, 0, 1));
        dw[1] |= uint32_t(detail::u(_3DScoreboardHashingMode, 4, 4));
        dw[1] |= uint32_t(detail::u(SubsliceHashingTableEnable, 5, 5));
        dw[1] |= uint32_t(detail::u(SliceHashingTableEnable, 6, 6));
        dw[1] |= uint32_t(detail::u(DX10OGLBorderModeforYCRCB, 10, 10));
        dw[1] |= uint32_t(detail::u(EnableOOOreadsinRCPB, 11, 11));
        dw[1] |= uint32_t(detail::i(CrossSliceHashingModeMask, 16, 17));
        dw[1] |= uint32_t(detail::u(_3DScoreboardHashingModeMask, 20, 20));
        dw[1] |= uint32_t(detail::u(SubsliceHashingTableEnableMask, 21, 21));
        dw[1] |= uint32_t(detail::u(SliceHashingTableEnableMask, 22, 22));
        dw[1] |= uint32_t(detail::u(DX10OGLBorderModeforYCRCBMask, 26, 26));
        dw[1] |= uint32_t(detail::u(EnableOOOreadsinRCPBMask, 27, 27));
        dw[2] |= uint32_t(detail::u(AMFSMOCS, 0, 6));
        dw[2] |= uint32_t(detail::u(StateCacheredirecttoCSsectionenable, 9, 9));
        dw[2] |= uint32_t(detail::u(AMFSMOCSMask, 16, 22));
        dw[2] |= uint32_t(detail::u(StateCacheredirecttoCSsectionenableMask, 25, 25));
        dw[3] |= uint32_t(detail::u(RCCRHWOOptimizationDisable, 15, 15));
        dw[3] |= uint32_t(detail::u(RCCRHWOOptimizationDisableMask, 31, 31));
    }
};

// instruction 3DSTATE_SLICE_TABLE_STATE_POINTERS (gen110.xml)
struct T3DSTATE_SLICE_TABLE_STATE_POINTERS {
    static constexpr uint32_t kLength = 2;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 0;
    uint32_t _3DCommandSubOpcode = 32;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    bool SliceHashStatePointerValid = false;
    uint64_t SliceHashTableStatePointer = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(SliceHashStatePointerValid, 0, 0));
        dw[1] |= uint32_t(detail::a(SliceHashTableStatePointer, 6, 31));
    }
};

// instruction 3DPRIMITIVE_EXTENDED (gen125.xml)
struct T3DPRIMITIVE_EXTENDED {
    static constexpr uint32_t kLength = 10;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t SEQUENTIAL = 0;
    static constexpr uint32_t RANDOM = 1;
    uint32_t DWordLength = 8;
    bool PredicateEnable = false;
    bool UAVCoherencyRequired = false;
    bool IndirectParameterEnable = false;
    bool ExtendedParametersPresent = 1;
    uint32_t TBIMREnable = 0;
    uint32_t _3DCommandSubOpcode = 0;
    uint32_t _3DCommandOpcode = 3;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t PrimitiveTopologyType = 0;
    uint32_t VertexAccessType = 0;
    bool EndOffsetEnable = false;
    uint32_t VertexCountPerInstance = 0;
    uint32_t StartVertexLocation = 0;
    uint32_t InstanceCount = 0;
    uint32_t StartInstanceLocation = 0;
    int32_t BaseVertexLocation = 0;
    uint32_t ExtendedParameter0 = 0;
    uint32_t ExtendedParameter1 = 0;
    uint32_t ExtendedParameter2 = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(PredicateEnable, 8, 8));
        dw[0] |= uint32_t(detail::u(UAVCoherencyRequired, 9, 9));
        dw[0] |= uint32_t(detail::u(IndirectParameterEnable, 10, 10));
        dw[0] |= uint32_t(detail::u(ExtendedParametersPresent, 11, 11));
        dw[0] |= uint32_t(detail::u(TBIMREnable, 13, 13));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(PrimitiveTopologyType, 0, 5));
        dw[1] |= uint32_t(detail::u(VertexAccessType, 8, 8));
        dw[1] |= uint32_t(detail::u(EndOffsetEnable, 9, 9));
        dw[2] |= uint32_t(detail::u(VertexCountPerInstance, 0, 31));
        dw[3] |= uint32_t(detail::u(StartVertexLocation, 0, 31));
        dw[4] |= uint32_t(detail::u(InstanceCount, 0, 31));
        dw[5] |= uint32_t(detail::u(StartInstanceLocation, 0, 31));
        dw[6] |= uint32_t(detail::i(BaseVertexLocation, 0, 31));
        dw[7] |= uint32_t(detail::u(ExtendedParameter0, 0, 31));
        dw[8] |= uint32_t(detail::u(ExtendedParameter1, 0, 31));
        dw[9] |= uint32_t(detail::u(ExtendedParameter2, 0, 31));
    }
};

// struct SLICE_HASH_TABLE (gen125.xml)
struct SLICE_HASH_TABLE {
    static constexpr uint32_t kLength = 224;
    uint32_t Entry[7][16][16]{};
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(Entry[0][0][0], 0, 3));
        dw[0] |= uint32_t(detail::u(Entry[0][0][1], 4, 7));
        dw[0] |= uint32_t(detail::u(Entry[0][0][2], 8, 11));
        dw[0] |= uint32_t(detail::u(Entry[0][0][3], 12, 15));
        dw[0] |= uint32_t(detail::u(Entry[0][0][4], 16, 19));
        dw[0] |= uint32_t(detail::u(Entry[0][0][5], 20, 23));
        dw[0] |= uint32_t(detail::u(Entry[0][0][6], 24, 27));
        dw[0] |= uint32_t(detail::u(Entry[0][0][7], 28, 31));
        dw[1] |= uint32_t(detail::u(Entry[0][0][8], 0, 3));
        dw[1] |= uint32_t(detail::u(Entry[0][0][9], 4, 7));
        dw[1] |= uint32_t(detail::u(Entry[0][0][10], 8, 11));
        dw[1] |= uint32_t(detail::u(Entry[0][0][11], 12, 15));
        dw[1] |= uint32_t(detail::u(Entry[0][0][12], 16, 19));
        dw[1] |= uint32_t(detail::u(Entry[0][0][13], 20, 23));
        dw[1] |= uint32_t(detail::u(Entry[0][0][14], 24, 27));
        dw[1] |= uint32_t(detail::u(Entry[0][0][15], 28, 31));
        dw[2] |= uint32_t(detail::u(Entry[0][1][0], 0, 3));
        dw[2] |= uint32_t(detail::u(Entry[0][1][1], 4, 7));
        dw[2] |= uint32_t(detail::u(Entry[0][1][2], 8, 11));
        dw[2] |= uint32_t(detail::u(Entry[0][1][3], 12, 15));
        dw[2] |= uint32_t(detail::u(Entry[0][1][4], 16, 19));
        dw[2] |= uint32_t(detail::u(Entry[0][1][5], 20, 23));
        dw[2] |= uint32_t(detail::u(Entry[0][1][6], 24, 27));
        dw[2] |= uint32_t(detail::u(Entry[0][1][7], 28, 31));
        dw[3] |= uint32_t(detail::u(Entry[0][1][8], 0, 3));
        dw[3] |= uint32_t(detail::u(Entry[0][1][9], 4, 7));
        dw[3] |= uint32_t(detail::u(Entry[0][1][10], 8, 11));
        dw[3] |= uint32_t(detail::u(Entry[0][1][11], 12, 15));
        dw[3] |= uint32_t(detail::u(Entry[0][1][12], 16, 19));
        dw[3] |= uint32_t(detail::u(Entry[0][1][13], 20, 23));
        dw[3] |= uint32_t(detail::u(Entry[0][1][14], 24, 27));
        dw[3] |= uint32_t(detail::u(Entry[0][1][15], 28, 31));
        dw[4] |= uint32_t(detail::u(Entry[0][2][0], 0, 3));
        dw[4] |= uint32_t(detail::u(Entry[0][2][1], 4, 7));
        dw[4] |= uint32_t(detail::u(Entry[0][2][2], 8, 11));
        dw[4] |= uint32_t(detail::u(Entry[0][2][3], 12, 15));
        dw[4] |= uint32_t(detail::u(Entry[0][2][4], 16, 19));
        dw[4] |= uint32_t(detail::u(Entry[0][2][5], 20, 23));
        dw[4] |= uint32_t(detail::u(Entry[0][2][6], 24, 27));
        dw[4] |= uint32_t(detail::u(Entry[0][2][7], 28, 31));
        dw[5] |= uint32_t(detail::u(Entry[0][2][8], 0, 3));
        dw[5] |= uint32_t(detail::u(Entry[0][2][9], 4, 7));
        dw[5] |= uint32_t(detail::u(Entry[0][2][10], 8, 11));
        dw[5] |= uint32_t(detail::u(Entry[0][2][11], 12, 15));
        dw[5] |= uint32_t(detail::u(Entry[0][2][12], 16, 19));
        dw[5] |= uint32_t(detail::u(Entry[0][2][13], 20, 23));
        dw[5] |= uint32_t(detail::u(Entry[0][2][14], 24, 27));
        dw[5] |= uint32_t(detail::u(Entry[0][2][15], 28, 31));
        dw[6] |= uint32_t(detail::u(Entry[0][3][0], 0, 3));
        dw[6] |= uint32_t(detail::u(Entry[0][3][1], 4, 7));
        dw[6] |= uint32_t(detail::u(Entry[0][3][2], 8, 11));
        dw[6] |= uint32_t(detail::u(Entry[0][3][3], 12, 15));
        dw[6] |= uint32_t(detail::u(Entry[0][3][4], 16, 19));
        dw[6] |= uint32_t(detail::u(Entry[0][3][5], 20, 23));
        dw[6] |= uint32_t(detail::u(Entry[0][3][6], 24, 27));
        dw[6] |= uint32_t(detail::u(Entry[0][3][7], 28, 31));
        dw[7] |= uint32_t(detail::u(Entry[0][3][8], 0, 3));
        dw[7] |= uint32_t(detail::u(Entry[0][3][9], 4, 7));
        dw[7] |= uint32_t(detail::u(Entry[0][3][10], 8, 11));
        dw[7] |= uint32_t(detail::u(Entry[0][3][11], 12, 15));
        dw[7] |= uint32_t(detail::u(Entry[0][3][12], 16, 19));
        dw[7] |= uint32_t(detail::u(Entry[0][3][13], 20, 23));
        dw[7] |= uint32_t(detail::u(Entry[0][3][14], 24, 27));
        dw[7] |= uint32_t(detail::u(Entry[0][3][15], 28, 31));
        dw[8] |= uint32_t(detail::u(Entry[0][4][0], 0, 3));
        dw[8] |= uint32_t(detail::u(Entry[0][4][1], 4, 7));
        dw[8] |= uint32_t(detail::u(Entry[0][4][2], 8, 11));
        dw[8] |= uint32_t(detail::u(Entry[0][4][3], 12, 15));
        dw[8] |= uint32_t(detail::u(Entry[0][4][4], 16, 19));
        dw[8] |= uint32_t(detail::u(Entry[0][4][5], 20, 23));
        dw[8] |= uint32_t(detail::u(Entry[0][4][6], 24, 27));
        dw[8] |= uint32_t(detail::u(Entry[0][4][7], 28, 31));
        dw[9] |= uint32_t(detail::u(Entry[0][4][8], 0, 3));
        dw[9] |= uint32_t(detail::u(Entry[0][4][9], 4, 7));
        dw[9] |= uint32_t(detail::u(Entry[0][4][10], 8, 11));
        dw[9] |= uint32_t(detail::u(Entry[0][4][11], 12, 15));
        dw[9] |= uint32_t(detail::u(Entry[0][4][12], 16, 19));
        dw[9] |= uint32_t(detail::u(Entry[0][4][13], 20, 23));
        dw[9] |= uint32_t(detail::u(Entry[0][4][14], 24, 27));
        dw[9] |= uint32_t(detail::u(Entry[0][4][15], 28, 31));
        dw[10] |= uint32_t(detail::u(Entry[0][5][0], 0, 3));
        dw[10] |= uint32_t(detail::u(Entry[0][5][1], 4, 7));
        dw[10] |= uint32_t(detail::u(Entry[0][5][2], 8, 11));
        dw[10] |= uint32_t(detail::u(Entry[0][5][3], 12, 15));
        dw[10] |= uint32_t(detail::u(Entry[0][5][4], 16, 19));
        dw[10] |= uint32_t(detail::u(Entry[0][5][5], 20, 23));
        dw[10] |= uint32_t(detail::u(Entry[0][5][6], 24, 27));
        dw[10] |= uint32_t(detail::u(Entry[0][5][7], 28, 31));
        dw[11] |= uint32_t(detail::u(Entry[0][5][8], 0, 3));
        dw[11] |= uint32_t(detail::u(Entry[0][5][9], 4, 7));
        dw[11] |= uint32_t(detail::u(Entry[0][5][10], 8, 11));
        dw[11] |= uint32_t(detail::u(Entry[0][5][11], 12, 15));
        dw[11] |= uint32_t(detail::u(Entry[0][5][12], 16, 19));
        dw[11] |= uint32_t(detail::u(Entry[0][5][13], 20, 23));
        dw[11] |= uint32_t(detail::u(Entry[0][5][14], 24, 27));
        dw[11] |= uint32_t(detail::u(Entry[0][5][15], 28, 31));
        dw[12] |= uint32_t(detail::u(Entry[0][6][0], 0, 3));
        dw[12] |= uint32_t(detail::u(Entry[0][6][1], 4, 7));
        dw[12] |= uint32_t(detail::u(Entry[0][6][2], 8, 11));
        dw[12] |= uint32_t(detail::u(Entry[0][6][3], 12, 15));
        dw[12] |= uint32_t(detail::u(Entry[0][6][4], 16, 19));
        dw[12] |= uint32_t(detail::u(Entry[0][6][5], 20, 23));
        dw[12] |= uint32_t(detail::u(Entry[0][6][6], 24, 27));
        dw[12] |= uint32_t(detail::u(Entry[0][6][7], 28, 31));
        dw[13] |= uint32_t(detail::u(Entry[0][6][8], 0, 3));
        dw[13] |= uint32_t(detail::u(Entry[0][6][9], 4, 7));
        dw[13] |= uint32_t(detail::u(Entry[0][6][10], 8, 11));
        dw[13] |= uint32_t(detail::u(Entry[0][6][11], 12, 15));
        dw[13] |= uint32_t(detail::u(Entry[0][6][12], 16, 19));
        dw[13] |= uint32_t(detail::u(Entry[0][6][13], 20, 23));
        dw[13] |= uint32_t(detail::u(Entry[0][6][14], 24, 27));
        dw[13] |= uint32_t(detail::u(Entry[0][6][15], 28, 31));
        dw[14] |= uint32_t(detail::u(Entry[0][7][0], 0, 3));
        dw[14] |= uint32_t(detail::u(Entry[0][7][1], 4, 7));
        dw[14] |= uint32_t(detail::u(Entry[0][7][2], 8, 11));
        dw[14] |= uint32_t(detail::u(Entry[0][7][3], 12, 15));
        dw[14] |= uint32_t(detail::u(Entry[0][7][4], 16, 19));
        dw[14] |= uint32_t(detail::u(Entry[0][7][5], 20, 23));
        dw[14] |= uint32_t(detail::u(Entry[0][7][6], 24, 27));
        dw[14] |= uint32_t(detail::u(Entry[0][7][7], 28, 31));
        dw[15] |= uint32_t(detail::u(Entry[0][7][8], 0, 3));
        dw[15] |= uint32_t(detail::u(Entry[0][7][9], 4, 7));
        dw[15] |= uint32_t(detail::u(Entry[0][7][10], 8, 11));
        dw[15] |= uint32_t(detail::u(Entry[0][7][11], 12, 15));
        dw[15] |= uint32_t(detail::u(Entry[0][7][12], 16, 19));
        dw[15] |= uint32_t(detail::u(Entry[0][7][13], 20, 23));
        dw[15] |= uint32_t(detail::u(Entry[0][7][14], 24, 27));
        dw[15] |= uint32_t(detail::u(Entry[0][7][15], 28, 31));
        dw[16] |= uint32_t(detail::u(Entry[0][8][0], 0, 3));
        dw[16] |= uint32_t(detail::u(Entry[0][8][1], 4, 7));
        dw[16] |= uint32_t(detail::u(Entry[0][8][2], 8, 11));
        dw[16] |= uint32_t(detail::u(Entry[0][8][3], 12, 15));
        dw[16] |= uint32_t(detail::u(Entry[0][8][4], 16, 19));
        dw[16] |= uint32_t(detail::u(Entry[0][8][5], 20, 23));
        dw[16] |= uint32_t(detail::u(Entry[0][8][6], 24, 27));
        dw[16] |= uint32_t(detail::u(Entry[0][8][7], 28, 31));
        dw[17] |= uint32_t(detail::u(Entry[0][8][8], 0, 3));
        dw[17] |= uint32_t(detail::u(Entry[0][8][9], 4, 7));
        dw[17] |= uint32_t(detail::u(Entry[0][8][10], 8, 11));
        dw[17] |= uint32_t(detail::u(Entry[0][8][11], 12, 15));
        dw[17] |= uint32_t(detail::u(Entry[0][8][12], 16, 19));
        dw[17] |= uint32_t(detail::u(Entry[0][8][13], 20, 23));
        dw[17] |= uint32_t(detail::u(Entry[0][8][14], 24, 27));
        dw[17] |= uint32_t(detail::u(Entry[0][8][15], 28, 31));
        dw[18] |= uint32_t(detail::u(Entry[0][9][0], 0, 3));
        dw[18] |= uint32_t(detail::u(Entry[0][9][1], 4, 7));
        dw[18] |= uint32_t(detail::u(Entry[0][9][2], 8, 11));
        dw[18] |= uint32_t(detail::u(Entry[0][9][3], 12, 15));
        dw[18] |= uint32_t(detail::u(Entry[0][9][4], 16, 19));
        dw[18] |= uint32_t(detail::u(Entry[0][9][5], 20, 23));
        dw[18] |= uint32_t(detail::u(Entry[0][9][6], 24, 27));
        dw[18] |= uint32_t(detail::u(Entry[0][9][7], 28, 31));
        dw[19] |= uint32_t(detail::u(Entry[0][9][8], 0, 3));
        dw[19] |= uint32_t(detail::u(Entry[0][9][9], 4, 7));
        dw[19] |= uint32_t(detail::u(Entry[0][9][10], 8, 11));
        dw[19] |= uint32_t(detail::u(Entry[0][9][11], 12, 15));
        dw[19] |= uint32_t(detail::u(Entry[0][9][12], 16, 19));
        dw[19] |= uint32_t(detail::u(Entry[0][9][13], 20, 23));
        dw[19] |= uint32_t(detail::u(Entry[0][9][14], 24, 27));
        dw[19] |= uint32_t(detail::u(Entry[0][9][15], 28, 31));
        dw[20] |= uint32_t(detail::u(Entry[0][10][0], 0, 3));
        dw[20] |= uint32_t(detail::u(Entry[0][10][1], 4, 7));
        dw[20] |= uint32_t(detail::u(Entry[0][10][2], 8, 11));
        dw[20] |= uint32_t(detail::u(Entry[0][10][3], 12, 15));
        dw[20] |= uint32_t(detail::u(Entry[0][10][4], 16, 19));
        dw[20] |= uint32_t(detail::u(Entry[0][10][5], 20, 23));
        dw[20] |= uint32_t(detail::u(Entry[0][10][6], 24, 27));
        dw[20] |= uint32_t(detail::u(Entry[0][10][7], 28, 31));
        dw[21] |= uint32_t(detail::u(Entry[0][10][8], 0, 3));
        dw[21] |= uint32_t(detail::u(Entry[0][10][9], 4, 7));
        dw[21] |= uint32_t(detail::u(Entry[0][10][10], 8, 11));
        dw[21] |= uint32_t(detail::u(Entry[0][10][11], 12, 15));
        dw[21] |= uint32_t(detail::u(Entry[0][10][12], 16, 19));
        dw[21] |= uint32_t(detail::u(Entry[0][10][13], 20, 23));
        dw[21] |= uint32_t(detail::u(Entry[0][10][14], 24, 27));
        dw[21] |= uint32_t(detail::u(Entry[0][10][15], 28, 31));
        dw[22] |= uint32_t(detail::u(Entry[0][11][0], 0, 3));
        dw[22] |= uint32_t(detail::u(Entry[0][11][1], 4, 7));
        dw[22] |= uint32_t(detail::u(Entry[0][11][2], 8, 11));
        dw[22] |= uint32_t(detail::u(Entry[0][11][3], 12, 15));
        dw[22] |= uint32_t(detail::u(Entry[0][11][4], 16, 19));
        dw[22] |= uint32_t(detail::u(Entry[0][11][5], 20, 23));
        dw[22] |= uint32_t(detail::u(Entry[0][11][6], 24, 27));
        dw[22] |= uint32_t(detail::u(Entry[0][11][7], 28, 31));
        dw[23] |= uint32_t(detail::u(Entry[0][11][8], 0, 3));
        dw[23] |= uint32_t(detail::u(Entry[0][11][9], 4, 7));
        dw[23] |= uint32_t(detail::u(Entry[0][11][10], 8, 11));
        dw[23] |= uint32_t(detail::u(Entry[0][11][11], 12, 15));
        dw[23] |= uint32_t(detail::u(Entry[0][11][12], 16, 19));
        dw[23] |= uint32_t(detail::u(Entry[0][11][13], 20, 23));
        dw[23] |= uint32_t(detail::u(Entry[0][11][14], 24, 27));
        dw[23] |= uint32_t(detail::u(Entry[0][11][15], 28, 31));
        dw[24] |= uint32_t(detail::u(Entry[0][12][0], 0, 3));
        dw[24] |= uint32_t(detail::u(Entry[0][12][1], 4, 7));
        dw[24] |= uint32_t(detail::u(Entry[0][12][2], 8, 11));
        dw[24] |= uint32_t(detail::u(Entry[0][12][3], 12, 15));
        dw[24] |= uint32_t(detail::u(Entry[0][12][4], 16, 19));
        dw[24] |= uint32_t(detail::u(Entry[0][12][5], 20, 23));
        dw[24] |= uint32_t(detail::u(Entry[0][12][6], 24, 27));
        dw[24] |= uint32_t(detail::u(Entry[0][12][7], 28, 31));
        dw[25] |= uint32_t(detail::u(Entry[0][12][8], 0, 3));
        dw[25] |= uint32_t(detail::u(Entry[0][12][9], 4, 7));
        dw[25] |= uint32_t(detail::u(Entry[0][12][10], 8, 11));
        dw[25] |= uint32_t(detail::u(Entry[0][12][11], 12, 15));
        dw[25] |= uint32_t(detail::u(Entry[0][12][12], 16, 19));
        dw[25] |= uint32_t(detail::u(Entry[0][12][13], 20, 23));
        dw[25] |= uint32_t(detail::u(Entry[0][12][14], 24, 27));
        dw[25] |= uint32_t(detail::u(Entry[0][12][15], 28, 31));
        dw[26] |= uint32_t(detail::u(Entry[0][13][0], 0, 3));
        dw[26] |= uint32_t(detail::u(Entry[0][13][1], 4, 7));
        dw[26] |= uint32_t(detail::u(Entry[0][13][2], 8, 11));
        dw[26] |= uint32_t(detail::u(Entry[0][13][3], 12, 15));
        dw[26] |= uint32_t(detail::u(Entry[0][13][4], 16, 19));
        dw[26] |= uint32_t(detail::u(Entry[0][13][5], 20, 23));
        dw[26] |= uint32_t(detail::u(Entry[0][13][6], 24, 27));
        dw[26] |= uint32_t(detail::u(Entry[0][13][7], 28, 31));
        dw[27] |= uint32_t(detail::u(Entry[0][13][8], 0, 3));
        dw[27] |= uint32_t(detail::u(Entry[0][13][9], 4, 7));
        dw[27] |= uint32_t(detail::u(Entry[0][13][10], 8, 11));
        dw[27] |= uint32_t(detail::u(Entry[0][13][11], 12, 15));
        dw[27] |= uint32_t(detail::u(Entry[0][13][12], 16, 19));
        dw[27] |= uint32_t(detail::u(Entry[0][13][13], 20, 23));
        dw[27] |= uint32_t(detail::u(Entry[0][13][14], 24, 27));
        dw[27] |= uint32_t(detail::u(Entry[0][13][15], 28, 31));
        dw[28] |= uint32_t(detail::u(Entry[0][14][0], 0, 3));
        dw[28] |= uint32_t(detail::u(Entry[0][14][1], 4, 7));
        dw[28] |= uint32_t(detail::u(Entry[0][14][2], 8, 11));
        dw[28] |= uint32_t(detail::u(Entry[0][14][3], 12, 15));
        dw[28] |= uint32_t(detail::u(Entry[0][14][4], 16, 19));
        dw[28] |= uint32_t(detail::u(Entry[0][14][5], 20, 23));
        dw[28] |= uint32_t(detail::u(Entry[0][14][6], 24, 27));
        dw[28] |= uint32_t(detail::u(Entry[0][14][7], 28, 31));
        dw[29] |= uint32_t(detail::u(Entry[0][14][8], 0, 3));
        dw[29] |= uint32_t(detail::u(Entry[0][14][9], 4, 7));
        dw[29] |= uint32_t(detail::u(Entry[0][14][10], 8, 11));
        dw[29] |= uint32_t(detail::u(Entry[0][14][11], 12, 15));
        dw[29] |= uint32_t(detail::u(Entry[0][14][12], 16, 19));
        dw[29] |= uint32_t(detail::u(Entry[0][14][13], 20, 23));
        dw[29] |= uint32_t(detail::u(Entry[0][14][14], 24, 27));
        dw[29] |= uint32_t(detail::u(Entry[0][14][15], 28, 31));
        dw[30] |= uint32_t(detail::u(Entry[0][15][0], 0, 3));
        dw[30] |= uint32_t(detail::u(Entry[0][15][1], 4, 7));
        dw[30] |= uint32_t(detail::u(Entry[0][15][2], 8, 11));
        dw[30] |= uint32_t(detail::u(Entry[0][15][3], 12, 15));
        dw[30] |= uint32_t(detail::u(Entry[0][15][4], 16, 19));
        dw[30] |= uint32_t(detail::u(Entry[0][15][5], 20, 23));
        dw[30] |= uint32_t(detail::u(Entry[0][15][6], 24, 27));
        dw[30] |= uint32_t(detail::u(Entry[0][15][7], 28, 31));
        dw[31] |= uint32_t(detail::u(Entry[0][15][8], 0, 3));
        dw[31] |= uint32_t(detail::u(Entry[0][15][9], 4, 7));
        dw[31] |= uint32_t(detail::u(Entry[0][15][10], 8, 11));
        dw[31] |= uint32_t(detail::u(Entry[0][15][11], 12, 15));
        dw[31] |= uint32_t(detail::u(Entry[0][15][12], 16, 19));
        dw[31] |= uint32_t(detail::u(Entry[0][15][13], 20, 23));
        dw[31] |= uint32_t(detail::u(Entry[0][15][14], 24, 27));
        dw[31] |= uint32_t(detail::u(Entry[0][15][15], 28, 31));
        dw[32] |= uint32_t(detail::u(Entry[1][0][0], 0, 3));
        dw[32] |= uint32_t(detail::u(Entry[1][0][1], 4, 7));
        dw[32] |= uint32_t(detail::u(Entry[1][0][2], 8, 11));
        dw[32] |= uint32_t(detail::u(Entry[1][0][3], 12, 15));
        dw[32] |= uint32_t(detail::u(Entry[1][0][4], 16, 19));
        dw[32] |= uint32_t(detail::u(Entry[1][0][5], 20, 23));
        dw[32] |= uint32_t(detail::u(Entry[1][0][6], 24, 27));
        dw[32] |= uint32_t(detail::u(Entry[1][0][7], 28, 31));
        dw[33] |= uint32_t(detail::u(Entry[1][0][8], 0, 3));
        dw[33] |= uint32_t(detail::u(Entry[1][0][9], 4, 7));
        dw[33] |= uint32_t(detail::u(Entry[1][0][10], 8, 11));
        dw[33] |= uint32_t(detail::u(Entry[1][0][11], 12, 15));
        dw[33] |= uint32_t(detail::u(Entry[1][0][12], 16, 19));
        dw[33] |= uint32_t(detail::u(Entry[1][0][13], 20, 23));
        dw[33] |= uint32_t(detail::u(Entry[1][0][14], 24, 27));
        dw[33] |= uint32_t(detail::u(Entry[1][0][15], 28, 31));
        dw[34] |= uint32_t(detail::u(Entry[1][1][0], 0, 3));
        dw[34] |= uint32_t(detail::u(Entry[1][1][1], 4, 7));
        dw[34] |= uint32_t(detail::u(Entry[1][1][2], 8, 11));
        dw[34] |= uint32_t(detail::u(Entry[1][1][3], 12, 15));
        dw[34] |= uint32_t(detail::u(Entry[1][1][4], 16, 19));
        dw[34] |= uint32_t(detail::u(Entry[1][1][5], 20, 23));
        dw[34] |= uint32_t(detail::u(Entry[1][1][6], 24, 27));
        dw[34] |= uint32_t(detail::u(Entry[1][1][7], 28, 31));
        dw[35] |= uint32_t(detail::u(Entry[1][1][8], 0, 3));
        dw[35] |= uint32_t(detail::u(Entry[1][1][9], 4, 7));
        dw[35] |= uint32_t(detail::u(Entry[1][1][10], 8, 11));
        dw[35] |= uint32_t(detail::u(Entry[1][1][11], 12, 15));
        dw[35] |= uint32_t(detail::u(Entry[1][1][12], 16, 19));
        dw[35] |= uint32_t(detail::u(Entry[1][1][13], 20, 23));
        dw[35] |= uint32_t(detail::u(Entry[1][1][14], 24, 27));
        dw[35] |= uint32_t(detail::u(Entry[1][1][15], 28, 31));
        dw[36] |= uint32_t(detail::u(Entry[1][2][0], 0, 3));
        dw[36] |= uint32_t(detail::u(Entry[1][2][1], 4, 7));
        dw[36] |= uint32_t(detail::u(Entry[1][2][2], 8, 11));
        dw[36] |= uint32_t(detail::u(Entry[1][2][3], 12, 15));
        dw[36] |= uint32_t(detail::u(Entry[1][2][4], 16, 19));
        dw[36] |= uint32_t(detail::u(Entry[1][2][5], 20, 23));
        dw[36] |= uint32_t(detail::u(Entry[1][2][6], 24, 27));
        dw[36] |= uint32_t(detail::u(Entry[1][2][7], 28, 31));
        dw[37] |= uint32_t(detail::u(Entry[1][2][8], 0, 3));
        dw[37] |= uint32_t(detail::u(Entry[1][2][9], 4, 7));
        dw[37] |= uint32_t(detail::u(Entry[1][2][10], 8, 11));
        dw[37] |= uint32_t(detail::u(Entry[1][2][11], 12, 15));
        dw[37] |= uint32_t(detail::u(Entry[1][2][12], 16, 19));
        dw[37] |= uint32_t(detail::u(Entry[1][2][13], 20, 23));
        dw[37] |= uint32_t(detail::u(Entry[1][2][14], 24, 27));
        dw[37] |= uint32_t(detail::u(Entry[1][2][15], 28, 31));
        dw[38] |= uint32_t(detail::u(Entry[1][3][0], 0, 3));
        dw[38] |= uint32_t(detail::u(Entry[1][3][1], 4, 7));
        dw[38] |= uint32_t(detail::u(Entry[1][3][2], 8, 11));
        dw[38] |= uint32_t(detail::u(Entry[1][3][3], 12, 15));
        dw[38] |= uint32_t(detail::u(Entry[1][3][4], 16, 19));
        dw[38] |= uint32_t(detail::u(Entry[1][3][5], 20, 23));
        dw[38] |= uint32_t(detail::u(Entry[1][3][6], 24, 27));
        dw[38] |= uint32_t(detail::u(Entry[1][3][7], 28, 31));
        dw[39] |= uint32_t(detail::u(Entry[1][3][8], 0, 3));
        dw[39] |= uint32_t(detail::u(Entry[1][3][9], 4, 7));
        dw[39] |= uint32_t(detail::u(Entry[1][3][10], 8, 11));
        dw[39] |= uint32_t(detail::u(Entry[1][3][11], 12, 15));
        dw[39] |= uint32_t(detail::u(Entry[1][3][12], 16, 19));
        dw[39] |= uint32_t(detail::u(Entry[1][3][13], 20, 23));
        dw[39] |= uint32_t(detail::u(Entry[1][3][14], 24, 27));
        dw[39] |= uint32_t(detail::u(Entry[1][3][15], 28, 31));
        dw[40] |= uint32_t(detail::u(Entry[1][4][0], 0, 3));
        dw[40] |= uint32_t(detail::u(Entry[1][4][1], 4, 7));
        dw[40] |= uint32_t(detail::u(Entry[1][4][2], 8, 11));
        dw[40] |= uint32_t(detail::u(Entry[1][4][3], 12, 15));
        dw[40] |= uint32_t(detail::u(Entry[1][4][4], 16, 19));
        dw[40] |= uint32_t(detail::u(Entry[1][4][5], 20, 23));
        dw[40] |= uint32_t(detail::u(Entry[1][4][6], 24, 27));
        dw[40] |= uint32_t(detail::u(Entry[1][4][7], 28, 31));
        dw[41] |= uint32_t(detail::u(Entry[1][4][8], 0, 3));
        dw[41] |= uint32_t(detail::u(Entry[1][4][9], 4, 7));
        dw[41] |= uint32_t(detail::u(Entry[1][4][10], 8, 11));
        dw[41] |= uint32_t(detail::u(Entry[1][4][11], 12, 15));
        dw[41] |= uint32_t(detail::u(Entry[1][4][12], 16, 19));
        dw[41] |= uint32_t(detail::u(Entry[1][4][13], 20, 23));
        dw[41] |= uint32_t(detail::u(Entry[1][4][14], 24, 27));
        dw[41] |= uint32_t(detail::u(Entry[1][4][15], 28, 31));
        dw[42] |= uint32_t(detail::u(Entry[1][5][0], 0, 3));
        dw[42] |= uint32_t(detail::u(Entry[1][5][1], 4, 7));
        dw[42] |= uint32_t(detail::u(Entry[1][5][2], 8, 11));
        dw[42] |= uint32_t(detail::u(Entry[1][5][3], 12, 15));
        dw[42] |= uint32_t(detail::u(Entry[1][5][4], 16, 19));
        dw[42] |= uint32_t(detail::u(Entry[1][5][5], 20, 23));
        dw[42] |= uint32_t(detail::u(Entry[1][5][6], 24, 27));
        dw[42] |= uint32_t(detail::u(Entry[1][5][7], 28, 31));
        dw[43] |= uint32_t(detail::u(Entry[1][5][8], 0, 3));
        dw[43] |= uint32_t(detail::u(Entry[1][5][9], 4, 7));
        dw[43] |= uint32_t(detail::u(Entry[1][5][10], 8, 11));
        dw[43] |= uint32_t(detail::u(Entry[1][5][11], 12, 15));
        dw[43] |= uint32_t(detail::u(Entry[1][5][12], 16, 19));
        dw[43] |= uint32_t(detail::u(Entry[1][5][13], 20, 23));
        dw[43] |= uint32_t(detail::u(Entry[1][5][14], 24, 27));
        dw[43] |= uint32_t(detail::u(Entry[1][5][15], 28, 31));
        dw[44] |= uint32_t(detail::u(Entry[1][6][0], 0, 3));
        dw[44] |= uint32_t(detail::u(Entry[1][6][1], 4, 7));
        dw[44] |= uint32_t(detail::u(Entry[1][6][2], 8, 11));
        dw[44] |= uint32_t(detail::u(Entry[1][6][3], 12, 15));
        dw[44] |= uint32_t(detail::u(Entry[1][6][4], 16, 19));
        dw[44] |= uint32_t(detail::u(Entry[1][6][5], 20, 23));
        dw[44] |= uint32_t(detail::u(Entry[1][6][6], 24, 27));
        dw[44] |= uint32_t(detail::u(Entry[1][6][7], 28, 31));
        dw[45] |= uint32_t(detail::u(Entry[1][6][8], 0, 3));
        dw[45] |= uint32_t(detail::u(Entry[1][6][9], 4, 7));
        dw[45] |= uint32_t(detail::u(Entry[1][6][10], 8, 11));
        dw[45] |= uint32_t(detail::u(Entry[1][6][11], 12, 15));
        dw[45] |= uint32_t(detail::u(Entry[1][6][12], 16, 19));
        dw[45] |= uint32_t(detail::u(Entry[1][6][13], 20, 23));
        dw[45] |= uint32_t(detail::u(Entry[1][6][14], 24, 27));
        dw[45] |= uint32_t(detail::u(Entry[1][6][15], 28, 31));
        dw[46] |= uint32_t(detail::u(Entry[1][7][0], 0, 3));
        dw[46] |= uint32_t(detail::u(Entry[1][7][1], 4, 7));
        dw[46] |= uint32_t(detail::u(Entry[1][7][2], 8, 11));
        dw[46] |= uint32_t(detail::u(Entry[1][7][3], 12, 15));
        dw[46] |= uint32_t(detail::u(Entry[1][7][4], 16, 19));
        dw[46] |= uint32_t(detail::u(Entry[1][7][5], 20, 23));
        dw[46] |= uint32_t(detail::u(Entry[1][7][6], 24, 27));
        dw[46] |= uint32_t(detail::u(Entry[1][7][7], 28, 31));
        dw[47] |= uint32_t(detail::u(Entry[1][7][8], 0, 3));
        dw[47] |= uint32_t(detail::u(Entry[1][7][9], 4, 7));
        dw[47] |= uint32_t(detail::u(Entry[1][7][10], 8, 11));
        dw[47] |= uint32_t(detail::u(Entry[1][7][11], 12, 15));
        dw[47] |= uint32_t(detail::u(Entry[1][7][12], 16, 19));
        dw[47] |= uint32_t(detail::u(Entry[1][7][13], 20, 23));
        dw[47] |= uint32_t(detail::u(Entry[1][7][14], 24, 27));
        dw[47] |= uint32_t(detail::u(Entry[1][7][15], 28, 31));
        dw[48] |= uint32_t(detail::u(Entry[1][8][0], 0, 3));
        dw[48] |= uint32_t(detail::u(Entry[1][8][1], 4, 7));
        dw[48] |= uint32_t(detail::u(Entry[1][8][2], 8, 11));
        dw[48] |= uint32_t(detail::u(Entry[1][8][3], 12, 15));
        dw[48] |= uint32_t(detail::u(Entry[1][8][4], 16, 19));
        dw[48] |= uint32_t(detail::u(Entry[1][8][5], 20, 23));
        dw[48] |= uint32_t(detail::u(Entry[1][8][6], 24, 27));
        dw[48] |= uint32_t(detail::u(Entry[1][8][7], 28, 31));
        dw[49] |= uint32_t(detail::u(Entry[1][8][8], 0, 3));
        dw[49] |= uint32_t(detail::u(Entry[1][8][9], 4, 7));
        dw[49] |= uint32_t(detail::u(Entry[1][8][10], 8, 11));
        dw[49] |= uint32_t(detail::u(Entry[1][8][11], 12, 15));
        dw[49] |= uint32_t(detail::u(Entry[1][8][12], 16, 19));
        dw[49] |= uint32_t(detail::u(Entry[1][8][13], 20, 23));
        dw[49] |= uint32_t(detail::u(Entry[1][8][14], 24, 27));
        dw[49] |= uint32_t(detail::u(Entry[1][8][15], 28, 31));
        dw[50] |= uint32_t(detail::u(Entry[1][9][0], 0, 3));
        dw[50] |= uint32_t(detail::u(Entry[1][9][1], 4, 7));
        dw[50] |= uint32_t(detail::u(Entry[1][9][2], 8, 11));
        dw[50] |= uint32_t(detail::u(Entry[1][9][3], 12, 15));
        dw[50] |= uint32_t(detail::u(Entry[1][9][4], 16, 19));
        dw[50] |= uint32_t(detail::u(Entry[1][9][5], 20, 23));
        dw[50] |= uint32_t(detail::u(Entry[1][9][6], 24, 27));
        dw[50] |= uint32_t(detail::u(Entry[1][9][7], 28, 31));
        dw[51] |= uint32_t(detail::u(Entry[1][9][8], 0, 3));
        dw[51] |= uint32_t(detail::u(Entry[1][9][9], 4, 7));
        dw[51] |= uint32_t(detail::u(Entry[1][9][10], 8, 11));
        dw[51] |= uint32_t(detail::u(Entry[1][9][11], 12, 15));
        dw[51] |= uint32_t(detail::u(Entry[1][9][12], 16, 19));
        dw[51] |= uint32_t(detail::u(Entry[1][9][13], 20, 23));
        dw[51] |= uint32_t(detail::u(Entry[1][9][14], 24, 27));
        dw[51] |= uint32_t(detail::u(Entry[1][9][15], 28, 31));
        dw[52] |= uint32_t(detail::u(Entry[1][10][0], 0, 3));
        dw[52] |= uint32_t(detail::u(Entry[1][10][1], 4, 7));
        dw[52] |= uint32_t(detail::u(Entry[1][10][2], 8, 11));
        dw[52] |= uint32_t(detail::u(Entry[1][10][3], 12, 15));
        dw[52] |= uint32_t(detail::u(Entry[1][10][4], 16, 19));
        dw[52] |= uint32_t(detail::u(Entry[1][10][5], 20, 23));
        dw[52] |= uint32_t(detail::u(Entry[1][10][6], 24, 27));
        dw[52] |= uint32_t(detail::u(Entry[1][10][7], 28, 31));
        dw[53] |= uint32_t(detail::u(Entry[1][10][8], 0, 3));
        dw[53] |= uint32_t(detail::u(Entry[1][10][9], 4, 7));
        dw[53] |= uint32_t(detail::u(Entry[1][10][10], 8, 11));
        dw[53] |= uint32_t(detail::u(Entry[1][10][11], 12, 15));
        dw[53] |= uint32_t(detail::u(Entry[1][10][12], 16, 19));
        dw[53] |= uint32_t(detail::u(Entry[1][10][13], 20, 23));
        dw[53] |= uint32_t(detail::u(Entry[1][10][14], 24, 27));
        dw[53] |= uint32_t(detail::u(Entry[1][10][15], 28, 31));
        dw[54] |= uint32_t(detail::u(Entry[1][11][0], 0, 3));
        dw[54] |= uint32_t(detail::u(Entry[1][11][1], 4, 7));
        dw[54] |= uint32_t(detail::u(Entry[1][11][2], 8, 11));
        dw[54] |= uint32_t(detail::u(Entry[1][11][3], 12, 15));
        dw[54] |= uint32_t(detail::u(Entry[1][11][4], 16, 19));
        dw[54] |= uint32_t(detail::u(Entry[1][11][5], 20, 23));
        dw[54] |= uint32_t(detail::u(Entry[1][11][6], 24, 27));
        dw[54] |= uint32_t(detail::u(Entry[1][11][7], 28, 31));
        dw[55] |= uint32_t(detail::u(Entry[1][11][8], 0, 3));
        dw[55] |= uint32_t(detail::u(Entry[1][11][9], 4, 7));
        dw[55] |= uint32_t(detail::u(Entry[1][11][10], 8, 11));
        dw[55] |= uint32_t(detail::u(Entry[1][11][11], 12, 15));
        dw[55] |= uint32_t(detail::u(Entry[1][11][12], 16, 19));
        dw[55] |= uint32_t(detail::u(Entry[1][11][13], 20, 23));
        dw[55] |= uint32_t(detail::u(Entry[1][11][14], 24, 27));
        dw[55] |= uint32_t(detail::u(Entry[1][11][15], 28, 31));
        dw[56] |= uint32_t(detail::u(Entry[1][12][0], 0, 3));
        dw[56] |= uint32_t(detail::u(Entry[1][12][1], 4, 7));
        dw[56] |= uint32_t(detail::u(Entry[1][12][2], 8, 11));
        dw[56] |= uint32_t(detail::u(Entry[1][12][3], 12, 15));
        dw[56] |= uint32_t(detail::u(Entry[1][12][4], 16, 19));
        dw[56] |= uint32_t(detail::u(Entry[1][12][5], 20, 23));
        dw[56] |= uint32_t(detail::u(Entry[1][12][6], 24, 27));
        dw[56] |= uint32_t(detail::u(Entry[1][12][7], 28, 31));
        dw[57] |= uint32_t(detail::u(Entry[1][12][8], 0, 3));
        dw[57] |= uint32_t(detail::u(Entry[1][12][9], 4, 7));
        dw[57] |= uint32_t(detail::u(Entry[1][12][10], 8, 11));
        dw[57] |= uint32_t(detail::u(Entry[1][12][11], 12, 15));
        dw[57] |= uint32_t(detail::u(Entry[1][12][12], 16, 19));
        dw[57] |= uint32_t(detail::u(Entry[1][12][13], 20, 23));
        dw[57] |= uint32_t(detail::u(Entry[1][12][14], 24, 27));
        dw[57] |= uint32_t(detail::u(Entry[1][12][15], 28, 31));
        dw[58] |= uint32_t(detail::u(Entry[1][13][0], 0, 3));
        dw[58] |= uint32_t(detail::u(Entry[1][13][1], 4, 7));
        dw[58] |= uint32_t(detail::u(Entry[1][13][2], 8, 11));
        dw[58] |= uint32_t(detail::u(Entry[1][13][3], 12, 15));
        dw[58] |= uint32_t(detail::u(Entry[1][13][4], 16, 19));
        dw[58] |= uint32_t(detail::u(Entry[1][13][5], 20, 23));
        dw[58] |= uint32_t(detail::u(Entry[1][13][6], 24, 27));
        dw[58] |= uint32_t(detail::u(Entry[1][13][7], 28, 31));
        dw[59] |= uint32_t(detail::u(Entry[1][13][8], 0, 3));
        dw[59] |= uint32_t(detail::u(Entry[1][13][9], 4, 7));
        dw[59] |= uint32_t(detail::u(Entry[1][13][10], 8, 11));
        dw[59] |= uint32_t(detail::u(Entry[1][13][11], 12, 15));
        dw[59] |= uint32_t(detail::u(Entry[1][13][12], 16, 19));
        dw[59] |= uint32_t(detail::u(Entry[1][13][13], 20, 23));
        dw[59] |= uint32_t(detail::u(Entry[1][13][14], 24, 27));
        dw[59] |= uint32_t(detail::u(Entry[1][13][15], 28, 31));
        dw[60] |= uint32_t(detail::u(Entry[1][14][0], 0, 3));
        dw[60] |= uint32_t(detail::u(Entry[1][14][1], 4, 7));
        dw[60] |= uint32_t(detail::u(Entry[1][14][2], 8, 11));
        dw[60] |= uint32_t(detail::u(Entry[1][14][3], 12, 15));
        dw[60] |= uint32_t(detail::u(Entry[1][14][4], 16, 19));
        dw[60] |= uint32_t(detail::u(Entry[1][14][5], 20, 23));
        dw[60] |= uint32_t(detail::u(Entry[1][14][6], 24, 27));
        dw[60] |= uint32_t(detail::u(Entry[1][14][7], 28, 31));
        dw[61] |= uint32_t(detail::u(Entry[1][14][8], 0, 3));
        dw[61] |= uint32_t(detail::u(Entry[1][14][9], 4, 7));
        dw[61] |= uint32_t(detail::u(Entry[1][14][10], 8, 11));
        dw[61] |= uint32_t(detail::u(Entry[1][14][11], 12, 15));
        dw[61] |= uint32_t(detail::u(Entry[1][14][12], 16, 19));
        dw[61] |= uint32_t(detail::u(Entry[1][14][13], 20, 23));
        dw[61] |= uint32_t(detail::u(Entry[1][14][14], 24, 27));
        dw[61] |= uint32_t(detail::u(Entry[1][14][15], 28, 31));
        dw[62] |= uint32_t(detail::u(Entry[1][15][0], 0, 3));
        dw[62] |= uint32_t(detail::u(Entry[1][15][1], 4, 7));
        dw[62] |= uint32_t(detail::u(Entry[1][15][2], 8, 11));
        dw[62] |= uint32_t(detail::u(Entry[1][15][3], 12, 15));
        dw[62] |= uint32_t(detail::u(Entry[1][15][4], 16, 19));
        dw[62] |= uint32_t(detail::u(Entry[1][15][5], 20, 23));
        dw[62] |= uint32_t(detail::u(Entry[1][15][6], 24, 27));
        dw[62] |= uint32_t(detail::u(Entry[1][15][7], 28, 31));
        dw[63] |= uint32_t(detail::u(Entry[1][15][8], 0, 3));
        dw[63] |= uint32_t(detail::u(Entry[1][15][9], 4, 7));
        dw[63] |= uint32_t(detail::u(Entry[1][15][10], 8, 11));
        dw[63] |= uint32_t(detail::u(Entry[1][15][11], 12, 15));
        dw[63] |= uint32_t(detail::u(Entry[1][15][12], 16, 19));
        dw[63] |= uint32_t(detail::u(Entry[1][15][13], 20, 23));
        dw[63] |= uint32_t(detail::u(Entry[1][15][14], 24, 27));
        dw[63] |= uint32_t(detail::u(Entry[1][15][15], 28, 31));
        dw[64] |= uint32_t(detail::u(Entry[2][0][0], 0, 3));
        dw[64] |= uint32_t(detail::u(Entry[2][0][1], 4, 7));
        dw[64] |= uint32_t(detail::u(Entry[2][0][2], 8, 11));
        dw[64] |= uint32_t(detail::u(Entry[2][0][3], 12, 15));
        dw[64] |= uint32_t(detail::u(Entry[2][0][4], 16, 19));
        dw[64] |= uint32_t(detail::u(Entry[2][0][5], 20, 23));
        dw[64] |= uint32_t(detail::u(Entry[2][0][6], 24, 27));
        dw[64] |= uint32_t(detail::u(Entry[2][0][7], 28, 31));
        dw[65] |= uint32_t(detail::u(Entry[2][0][8], 0, 3));
        dw[65] |= uint32_t(detail::u(Entry[2][0][9], 4, 7));
        dw[65] |= uint32_t(detail::u(Entry[2][0][10], 8, 11));
        dw[65] |= uint32_t(detail::u(Entry[2][0][11], 12, 15));
        dw[65] |= uint32_t(detail::u(Entry[2][0][12], 16, 19));
        dw[65] |= uint32_t(detail::u(Entry[2][0][13], 20, 23));
        dw[65] |= uint32_t(detail::u(Entry[2][0][14], 24, 27));
        dw[65] |= uint32_t(detail::u(Entry[2][0][15], 28, 31));
        dw[66] |= uint32_t(detail::u(Entry[2][1][0], 0, 3));
        dw[66] |= uint32_t(detail::u(Entry[2][1][1], 4, 7));
        dw[66] |= uint32_t(detail::u(Entry[2][1][2], 8, 11));
        dw[66] |= uint32_t(detail::u(Entry[2][1][3], 12, 15));
        dw[66] |= uint32_t(detail::u(Entry[2][1][4], 16, 19));
        dw[66] |= uint32_t(detail::u(Entry[2][1][5], 20, 23));
        dw[66] |= uint32_t(detail::u(Entry[2][1][6], 24, 27));
        dw[66] |= uint32_t(detail::u(Entry[2][1][7], 28, 31));
        dw[67] |= uint32_t(detail::u(Entry[2][1][8], 0, 3));
        dw[67] |= uint32_t(detail::u(Entry[2][1][9], 4, 7));
        dw[67] |= uint32_t(detail::u(Entry[2][1][10], 8, 11));
        dw[67] |= uint32_t(detail::u(Entry[2][1][11], 12, 15));
        dw[67] |= uint32_t(detail::u(Entry[2][1][12], 16, 19));
        dw[67] |= uint32_t(detail::u(Entry[2][1][13], 20, 23));
        dw[67] |= uint32_t(detail::u(Entry[2][1][14], 24, 27));
        dw[67] |= uint32_t(detail::u(Entry[2][1][15], 28, 31));
        dw[68] |= uint32_t(detail::u(Entry[2][2][0], 0, 3));
        dw[68] |= uint32_t(detail::u(Entry[2][2][1], 4, 7));
        dw[68] |= uint32_t(detail::u(Entry[2][2][2], 8, 11));
        dw[68] |= uint32_t(detail::u(Entry[2][2][3], 12, 15));
        dw[68] |= uint32_t(detail::u(Entry[2][2][4], 16, 19));
        dw[68] |= uint32_t(detail::u(Entry[2][2][5], 20, 23));
        dw[68] |= uint32_t(detail::u(Entry[2][2][6], 24, 27));
        dw[68] |= uint32_t(detail::u(Entry[2][2][7], 28, 31));
        dw[69] |= uint32_t(detail::u(Entry[2][2][8], 0, 3));
        dw[69] |= uint32_t(detail::u(Entry[2][2][9], 4, 7));
        dw[69] |= uint32_t(detail::u(Entry[2][2][10], 8, 11));
        dw[69] |= uint32_t(detail::u(Entry[2][2][11], 12, 15));
        dw[69] |= uint32_t(detail::u(Entry[2][2][12], 16, 19));
        dw[69] |= uint32_t(detail::u(Entry[2][2][13], 20, 23));
        dw[69] |= uint32_t(detail::u(Entry[2][2][14], 24, 27));
        dw[69] |= uint32_t(detail::u(Entry[2][2][15], 28, 31));
        dw[70] |= uint32_t(detail::u(Entry[2][3][0], 0, 3));
        dw[70] |= uint32_t(detail::u(Entry[2][3][1], 4, 7));
        dw[70] |= uint32_t(detail::u(Entry[2][3][2], 8, 11));
        dw[70] |= uint32_t(detail::u(Entry[2][3][3], 12, 15));
        dw[70] |= uint32_t(detail::u(Entry[2][3][4], 16, 19));
        dw[70] |= uint32_t(detail::u(Entry[2][3][5], 20, 23));
        dw[70] |= uint32_t(detail::u(Entry[2][3][6], 24, 27));
        dw[70] |= uint32_t(detail::u(Entry[2][3][7], 28, 31));
        dw[71] |= uint32_t(detail::u(Entry[2][3][8], 0, 3));
        dw[71] |= uint32_t(detail::u(Entry[2][3][9], 4, 7));
        dw[71] |= uint32_t(detail::u(Entry[2][3][10], 8, 11));
        dw[71] |= uint32_t(detail::u(Entry[2][3][11], 12, 15));
        dw[71] |= uint32_t(detail::u(Entry[2][3][12], 16, 19));
        dw[71] |= uint32_t(detail::u(Entry[2][3][13], 20, 23));
        dw[71] |= uint32_t(detail::u(Entry[2][3][14], 24, 27));
        dw[71] |= uint32_t(detail::u(Entry[2][3][15], 28, 31));
        dw[72] |= uint32_t(detail::u(Entry[2][4][0], 0, 3));
        dw[72] |= uint32_t(detail::u(Entry[2][4][1], 4, 7));
        dw[72] |= uint32_t(detail::u(Entry[2][4][2], 8, 11));
        dw[72] |= uint32_t(detail::u(Entry[2][4][3], 12, 15));
        dw[72] |= uint32_t(detail::u(Entry[2][4][4], 16, 19));
        dw[72] |= uint32_t(detail::u(Entry[2][4][5], 20, 23));
        dw[72] |= uint32_t(detail::u(Entry[2][4][6], 24, 27));
        dw[72] |= uint32_t(detail::u(Entry[2][4][7], 28, 31));
        dw[73] |= uint32_t(detail::u(Entry[2][4][8], 0, 3));
        dw[73] |= uint32_t(detail::u(Entry[2][4][9], 4, 7));
        dw[73] |= uint32_t(detail::u(Entry[2][4][10], 8, 11));
        dw[73] |= uint32_t(detail::u(Entry[2][4][11], 12, 15));
        dw[73] |= uint32_t(detail::u(Entry[2][4][12], 16, 19));
        dw[73] |= uint32_t(detail::u(Entry[2][4][13], 20, 23));
        dw[73] |= uint32_t(detail::u(Entry[2][4][14], 24, 27));
        dw[73] |= uint32_t(detail::u(Entry[2][4][15], 28, 31));
        dw[74] |= uint32_t(detail::u(Entry[2][5][0], 0, 3));
        dw[74] |= uint32_t(detail::u(Entry[2][5][1], 4, 7));
        dw[74] |= uint32_t(detail::u(Entry[2][5][2], 8, 11));
        dw[74] |= uint32_t(detail::u(Entry[2][5][3], 12, 15));
        dw[74] |= uint32_t(detail::u(Entry[2][5][4], 16, 19));
        dw[74] |= uint32_t(detail::u(Entry[2][5][5], 20, 23));
        dw[74] |= uint32_t(detail::u(Entry[2][5][6], 24, 27));
        dw[74] |= uint32_t(detail::u(Entry[2][5][7], 28, 31));
        dw[75] |= uint32_t(detail::u(Entry[2][5][8], 0, 3));
        dw[75] |= uint32_t(detail::u(Entry[2][5][9], 4, 7));
        dw[75] |= uint32_t(detail::u(Entry[2][5][10], 8, 11));
        dw[75] |= uint32_t(detail::u(Entry[2][5][11], 12, 15));
        dw[75] |= uint32_t(detail::u(Entry[2][5][12], 16, 19));
        dw[75] |= uint32_t(detail::u(Entry[2][5][13], 20, 23));
        dw[75] |= uint32_t(detail::u(Entry[2][5][14], 24, 27));
        dw[75] |= uint32_t(detail::u(Entry[2][5][15], 28, 31));
        dw[76] |= uint32_t(detail::u(Entry[2][6][0], 0, 3));
        dw[76] |= uint32_t(detail::u(Entry[2][6][1], 4, 7));
        dw[76] |= uint32_t(detail::u(Entry[2][6][2], 8, 11));
        dw[76] |= uint32_t(detail::u(Entry[2][6][3], 12, 15));
        dw[76] |= uint32_t(detail::u(Entry[2][6][4], 16, 19));
        dw[76] |= uint32_t(detail::u(Entry[2][6][5], 20, 23));
        dw[76] |= uint32_t(detail::u(Entry[2][6][6], 24, 27));
        dw[76] |= uint32_t(detail::u(Entry[2][6][7], 28, 31));
        dw[77] |= uint32_t(detail::u(Entry[2][6][8], 0, 3));
        dw[77] |= uint32_t(detail::u(Entry[2][6][9], 4, 7));
        dw[77] |= uint32_t(detail::u(Entry[2][6][10], 8, 11));
        dw[77] |= uint32_t(detail::u(Entry[2][6][11], 12, 15));
        dw[77] |= uint32_t(detail::u(Entry[2][6][12], 16, 19));
        dw[77] |= uint32_t(detail::u(Entry[2][6][13], 20, 23));
        dw[77] |= uint32_t(detail::u(Entry[2][6][14], 24, 27));
        dw[77] |= uint32_t(detail::u(Entry[2][6][15], 28, 31));
        dw[78] |= uint32_t(detail::u(Entry[2][7][0], 0, 3));
        dw[78] |= uint32_t(detail::u(Entry[2][7][1], 4, 7));
        dw[78] |= uint32_t(detail::u(Entry[2][7][2], 8, 11));
        dw[78] |= uint32_t(detail::u(Entry[2][7][3], 12, 15));
        dw[78] |= uint32_t(detail::u(Entry[2][7][4], 16, 19));
        dw[78] |= uint32_t(detail::u(Entry[2][7][5], 20, 23));
        dw[78] |= uint32_t(detail::u(Entry[2][7][6], 24, 27));
        dw[78] |= uint32_t(detail::u(Entry[2][7][7], 28, 31));
        dw[79] |= uint32_t(detail::u(Entry[2][7][8], 0, 3));
        dw[79] |= uint32_t(detail::u(Entry[2][7][9], 4, 7));
        dw[79] |= uint32_t(detail::u(Entry[2][7][10], 8, 11));
        dw[79] |= uint32_t(detail::u(Entry[2][7][11], 12, 15));
        dw[79] |= uint32_t(detail::u(Entry[2][7][12], 16, 19));
        dw[79] |= uint32_t(detail::u(Entry[2][7][13], 20, 23));
        dw[79] |= uint32_t(detail::u(Entry[2][7][14], 24, 27));
        dw[79] |= uint32_t(detail::u(Entry[2][7][15], 28, 31));
        dw[80] |= uint32_t(detail::u(Entry[2][8][0], 0, 3));
        dw[80] |= uint32_t(detail::u(Entry[2][8][1], 4, 7));
        dw[80] |= uint32_t(detail::u(Entry[2][8][2], 8, 11));
        dw[80] |= uint32_t(detail::u(Entry[2][8][3], 12, 15));
        dw[80] |= uint32_t(detail::u(Entry[2][8][4], 16, 19));
        dw[80] |= uint32_t(detail::u(Entry[2][8][5], 20, 23));
        dw[80] |= uint32_t(detail::u(Entry[2][8][6], 24, 27));
        dw[80] |= uint32_t(detail::u(Entry[2][8][7], 28, 31));
        dw[81] |= uint32_t(detail::u(Entry[2][8][8], 0, 3));
        dw[81] |= uint32_t(detail::u(Entry[2][8][9], 4, 7));
        dw[81] |= uint32_t(detail::u(Entry[2][8][10], 8, 11));
        dw[81] |= uint32_t(detail::u(Entry[2][8][11], 12, 15));
        dw[81] |= uint32_t(detail::u(Entry[2][8][12], 16, 19));
        dw[81] |= uint32_t(detail::u(Entry[2][8][13], 20, 23));
        dw[81] |= uint32_t(detail::u(Entry[2][8][14], 24, 27));
        dw[81] |= uint32_t(detail::u(Entry[2][8][15], 28, 31));
        dw[82] |= uint32_t(detail::u(Entry[2][9][0], 0, 3));
        dw[82] |= uint32_t(detail::u(Entry[2][9][1], 4, 7));
        dw[82] |= uint32_t(detail::u(Entry[2][9][2], 8, 11));
        dw[82] |= uint32_t(detail::u(Entry[2][9][3], 12, 15));
        dw[82] |= uint32_t(detail::u(Entry[2][9][4], 16, 19));
        dw[82] |= uint32_t(detail::u(Entry[2][9][5], 20, 23));
        dw[82] |= uint32_t(detail::u(Entry[2][9][6], 24, 27));
        dw[82] |= uint32_t(detail::u(Entry[2][9][7], 28, 31));
        dw[83] |= uint32_t(detail::u(Entry[2][9][8], 0, 3));
        dw[83] |= uint32_t(detail::u(Entry[2][9][9], 4, 7));
        dw[83] |= uint32_t(detail::u(Entry[2][9][10], 8, 11));
        dw[83] |= uint32_t(detail::u(Entry[2][9][11], 12, 15));
        dw[83] |= uint32_t(detail::u(Entry[2][9][12], 16, 19));
        dw[83] |= uint32_t(detail::u(Entry[2][9][13], 20, 23));
        dw[83] |= uint32_t(detail::u(Entry[2][9][14], 24, 27));
        dw[83] |= uint32_t(detail::u(Entry[2][9][15], 28, 31));
        dw[84] |= uint32_t(detail::u(Entry[2][10][0], 0, 3));
        dw[84] |= uint32_t(detail::u(Entry[2][10][1], 4, 7));
        dw[84] |= uint32_t(detail::u(Entry[2][10][2], 8, 11));
        dw[84] |= uint32_t(detail::u(Entry[2][10][3], 12, 15));
        dw[84] |= uint32_t(detail::u(Entry[2][10][4], 16, 19));
        dw[84] |= uint32_t(detail::u(Entry[2][10][5], 20, 23));
        dw[84] |= uint32_t(detail::u(Entry[2][10][6], 24, 27));
        dw[84] |= uint32_t(detail::u(Entry[2][10][7], 28, 31));
        dw[85] |= uint32_t(detail::u(Entry[2][10][8], 0, 3));
        dw[85] |= uint32_t(detail::u(Entry[2][10][9], 4, 7));
        dw[85] |= uint32_t(detail::u(Entry[2][10][10], 8, 11));
        dw[85] |= uint32_t(detail::u(Entry[2][10][11], 12, 15));
        dw[85] |= uint32_t(detail::u(Entry[2][10][12], 16, 19));
        dw[85] |= uint32_t(detail::u(Entry[2][10][13], 20, 23));
        dw[85] |= uint32_t(detail::u(Entry[2][10][14], 24, 27));
        dw[85] |= uint32_t(detail::u(Entry[2][10][15], 28, 31));
        dw[86] |= uint32_t(detail::u(Entry[2][11][0], 0, 3));
        dw[86] |= uint32_t(detail::u(Entry[2][11][1], 4, 7));
        dw[86] |= uint32_t(detail::u(Entry[2][11][2], 8, 11));
        dw[86] |= uint32_t(detail::u(Entry[2][11][3], 12, 15));
        dw[86] |= uint32_t(detail::u(Entry[2][11][4], 16, 19));
        dw[86] |= uint32_t(detail::u(Entry[2][11][5], 20, 23));
        dw[86] |= uint32_t(detail::u(Entry[2][11][6], 24, 27));
        dw[86] |= uint32_t(detail::u(Entry[2][11][7], 28, 31));
        dw[87] |= uint32_t(detail::u(Entry[2][11][8], 0, 3));
        dw[87] |= uint32_t(detail::u(Entry[2][11][9], 4, 7));
        dw[87] |= uint32_t(detail::u(Entry[2][11][10], 8, 11));
        dw[87] |= uint32_t(detail::u(Entry[2][11][11], 12, 15));
        dw[87] |= uint32_t(detail::u(Entry[2][11][12], 16, 19));
        dw[87] |= uint32_t(detail::u(Entry[2][11][13], 20, 23));
        dw[87] |= uint32_t(detail::u(Entry[2][11][14], 24, 27));
        dw[87] |= uint32_t(detail::u(Entry[2][11][15], 28, 31));
        dw[88] |= uint32_t(detail::u(Entry[2][12][0], 0, 3));
        dw[88] |= uint32_t(detail::u(Entry[2][12][1], 4, 7));
        dw[88] |= uint32_t(detail::u(Entry[2][12][2], 8, 11));
        dw[88] |= uint32_t(detail::u(Entry[2][12][3], 12, 15));
        dw[88] |= uint32_t(detail::u(Entry[2][12][4], 16, 19));
        dw[88] |= uint32_t(detail::u(Entry[2][12][5], 20, 23));
        dw[88] |= uint32_t(detail::u(Entry[2][12][6], 24, 27));
        dw[88] |= uint32_t(detail::u(Entry[2][12][7], 28, 31));
        dw[89] |= uint32_t(detail::u(Entry[2][12][8], 0, 3));
        dw[89] |= uint32_t(detail::u(Entry[2][12][9], 4, 7));
        dw[89] |= uint32_t(detail::u(Entry[2][12][10], 8, 11));
        dw[89] |= uint32_t(detail::u(Entry[2][12][11], 12, 15));
        dw[89] |= uint32_t(detail::u(Entry[2][12][12], 16, 19));
        dw[89] |= uint32_t(detail::u(Entry[2][12][13], 20, 23));
        dw[89] |= uint32_t(detail::u(Entry[2][12][14], 24, 27));
        dw[89] |= uint32_t(detail::u(Entry[2][12][15], 28, 31));
        dw[90] |= uint32_t(detail::u(Entry[2][13][0], 0, 3));
        dw[90] |= uint32_t(detail::u(Entry[2][13][1], 4, 7));
        dw[90] |= uint32_t(detail::u(Entry[2][13][2], 8, 11));
        dw[90] |= uint32_t(detail::u(Entry[2][13][3], 12, 15));
        dw[90] |= uint32_t(detail::u(Entry[2][13][4], 16, 19));
        dw[90] |= uint32_t(detail::u(Entry[2][13][5], 20, 23));
        dw[90] |= uint32_t(detail::u(Entry[2][13][6], 24, 27));
        dw[90] |= uint32_t(detail::u(Entry[2][13][7], 28, 31));
        dw[91] |= uint32_t(detail::u(Entry[2][13][8], 0, 3));
        dw[91] |= uint32_t(detail::u(Entry[2][13][9], 4, 7));
        dw[91] |= uint32_t(detail::u(Entry[2][13][10], 8, 11));
        dw[91] |= uint32_t(detail::u(Entry[2][13][11], 12, 15));
        dw[91] |= uint32_t(detail::u(Entry[2][13][12], 16, 19));
        dw[91] |= uint32_t(detail::u(Entry[2][13][13], 20, 23));
        dw[91] |= uint32_t(detail::u(Entry[2][13][14], 24, 27));
        dw[91] |= uint32_t(detail::u(Entry[2][13][15], 28, 31));
        dw[92] |= uint32_t(detail::u(Entry[2][14][0], 0, 3));
        dw[92] |= uint32_t(detail::u(Entry[2][14][1], 4, 7));
        dw[92] |= uint32_t(detail::u(Entry[2][14][2], 8, 11));
        dw[92] |= uint32_t(detail::u(Entry[2][14][3], 12, 15));
        dw[92] |= uint32_t(detail::u(Entry[2][14][4], 16, 19));
        dw[92] |= uint32_t(detail::u(Entry[2][14][5], 20, 23));
        dw[92] |= uint32_t(detail::u(Entry[2][14][6], 24, 27));
        dw[92] |= uint32_t(detail::u(Entry[2][14][7], 28, 31));
        dw[93] |= uint32_t(detail::u(Entry[2][14][8], 0, 3));
        dw[93] |= uint32_t(detail::u(Entry[2][14][9], 4, 7));
        dw[93] |= uint32_t(detail::u(Entry[2][14][10], 8, 11));
        dw[93] |= uint32_t(detail::u(Entry[2][14][11], 12, 15));
        dw[93] |= uint32_t(detail::u(Entry[2][14][12], 16, 19));
        dw[93] |= uint32_t(detail::u(Entry[2][14][13], 20, 23));
        dw[93] |= uint32_t(detail::u(Entry[2][14][14], 24, 27));
        dw[93] |= uint32_t(detail::u(Entry[2][14][15], 28, 31));
        dw[94] |= uint32_t(detail::u(Entry[2][15][0], 0, 3));
        dw[94] |= uint32_t(detail::u(Entry[2][15][1], 4, 7));
        dw[94] |= uint32_t(detail::u(Entry[2][15][2], 8, 11));
        dw[94] |= uint32_t(detail::u(Entry[2][15][3], 12, 15));
        dw[94] |= uint32_t(detail::u(Entry[2][15][4], 16, 19));
        dw[94] |= uint32_t(detail::u(Entry[2][15][5], 20, 23));
        dw[94] |= uint32_t(detail::u(Entry[2][15][6], 24, 27));
        dw[94] |= uint32_t(detail::u(Entry[2][15][7], 28, 31));
        dw[95] |= uint32_t(detail::u(Entry[2][15][8], 0, 3));
        dw[95] |= uint32_t(detail::u(Entry[2][15][9], 4, 7));
        dw[95] |= uint32_t(detail::u(Entry[2][15][10], 8, 11));
        dw[95] |= uint32_t(detail::u(Entry[2][15][11], 12, 15));
        dw[95] |= uint32_t(detail::u(Entry[2][15][12], 16, 19));
        dw[95] |= uint32_t(detail::u(Entry[2][15][13], 20, 23));
        dw[95] |= uint32_t(detail::u(Entry[2][15][14], 24, 27));
        dw[95] |= uint32_t(detail::u(Entry[2][15][15], 28, 31));
        dw[96] |= uint32_t(detail::u(Entry[3][0][0], 0, 3));
        dw[96] |= uint32_t(detail::u(Entry[3][0][1], 4, 7));
        dw[96] |= uint32_t(detail::u(Entry[3][0][2], 8, 11));
        dw[96] |= uint32_t(detail::u(Entry[3][0][3], 12, 15));
        dw[96] |= uint32_t(detail::u(Entry[3][0][4], 16, 19));
        dw[96] |= uint32_t(detail::u(Entry[3][0][5], 20, 23));
        dw[96] |= uint32_t(detail::u(Entry[3][0][6], 24, 27));
        dw[96] |= uint32_t(detail::u(Entry[3][0][7], 28, 31));
        dw[97] |= uint32_t(detail::u(Entry[3][0][8], 0, 3));
        dw[97] |= uint32_t(detail::u(Entry[3][0][9], 4, 7));
        dw[97] |= uint32_t(detail::u(Entry[3][0][10], 8, 11));
        dw[97] |= uint32_t(detail::u(Entry[3][0][11], 12, 15));
        dw[97] |= uint32_t(detail::u(Entry[3][0][12], 16, 19));
        dw[97] |= uint32_t(detail::u(Entry[3][0][13], 20, 23));
        dw[97] |= uint32_t(detail::u(Entry[3][0][14], 24, 27));
        dw[97] |= uint32_t(detail::u(Entry[3][0][15], 28, 31));
        dw[98] |= uint32_t(detail::u(Entry[3][1][0], 0, 3));
        dw[98] |= uint32_t(detail::u(Entry[3][1][1], 4, 7));
        dw[98] |= uint32_t(detail::u(Entry[3][1][2], 8, 11));
        dw[98] |= uint32_t(detail::u(Entry[3][1][3], 12, 15));
        dw[98] |= uint32_t(detail::u(Entry[3][1][4], 16, 19));
        dw[98] |= uint32_t(detail::u(Entry[3][1][5], 20, 23));
        dw[98] |= uint32_t(detail::u(Entry[3][1][6], 24, 27));
        dw[98] |= uint32_t(detail::u(Entry[3][1][7], 28, 31));
        dw[99] |= uint32_t(detail::u(Entry[3][1][8], 0, 3));
        dw[99] |= uint32_t(detail::u(Entry[3][1][9], 4, 7));
        dw[99] |= uint32_t(detail::u(Entry[3][1][10], 8, 11));
        dw[99] |= uint32_t(detail::u(Entry[3][1][11], 12, 15));
        dw[99] |= uint32_t(detail::u(Entry[3][1][12], 16, 19));
        dw[99] |= uint32_t(detail::u(Entry[3][1][13], 20, 23));
        dw[99] |= uint32_t(detail::u(Entry[3][1][14], 24, 27));
        dw[99] |= uint32_t(detail::u(Entry[3][1][15], 28, 31));
        dw[100] |= uint32_t(detail::u(Entry[3][2][0], 0, 3));
        dw[100] |= uint32_t(detail::u(Entry[3][2][1], 4, 7));
        dw[100] |= uint32_t(detail::u(Entry[3][2][2], 8, 11));
        dw[100] |= uint32_t(detail::u(Entry[3][2][3], 12, 15));
        dw[100] |= uint32_t(detail::u(Entry[3][2][4], 16, 19));
        dw[100] |= uint32_t(detail::u(Entry[3][2][5], 20, 23));
        dw[100] |= uint32_t(detail::u(Entry[3][2][6], 24, 27));
        dw[100] |= uint32_t(detail::u(Entry[3][2][7], 28, 31));
        dw[101] |= uint32_t(detail::u(Entry[3][2][8], 0, 3));
        dw[101] |= uint32_t(detail::u(Entry[3][2][9], 4, 7));
        dw[101] |= uint32_t(detail::u(Entry[3][2][10], 8, 11));
        dw[101] |= uint32_t(detail::u(Entry[3][2][11], 12, 15));
        dw[101] |= uint32_t(detail::u(Entry[3][2][12], 16, 19));
        dw[101] |= uint32_t(detail::u(Entry[3][2][13], 20, 23));
        dw[101] |= uint32_t(detail::u(Entry[3][2][14], 24, 27));
        dw[101] |= uint32_t(detail::u(Entry[3][2][15], 28, 31));
        dw[102] |= uint32_t(detail::u(Entry[3][3][0], 0, 3));
        dw[102] |= uint32_t(detail::u(Entry[3][3][1], 4, 7));
        dw[102] |= uint32_t(detail::u(Entry[3][3][2], 8, 11));
        dw[102] |= uint32_t(detail::u(Entry[3][3][3], 12, 15));
        dw[102] |= uint32_t(detail::u(Entry[3][3][4], 16, 19));
        dw[102] |= uint32_t(detail::u(Entry[3][3][5], 20, 23));
        dw[102] |= uint32_t(detail::u(Entry[3][3][6], 24, 27));
        dw[102] |= uint32_t(detail::u(Entry[3][3][7], 28, 31));
        dw[103] |= uint32_t(detail::u(Entry[3][3][8], 0, 3));
        dw[103] |= uint32_t(detail::u(Entry[3][3][9], 4, 7));
        dw[103] |= uint32_t(detail::u(Entry[3][3][10], 8, 11));
        dw[103] |= uint32_t(detail::u(Entry[3][3][11], 12, 15));
        dw[103] |= uint32_t(detail::u(Entry[3][3][12], 16, 19));
        dw[103] |= uint32_t(detail::u(Entry[3][3][13], 20, 23));
        dw[103] |= uint32_t(detail::u(Entry[3][3][14], 24, 27));
        dw[103] |= uint32_t(detail::u(Entry[3][3][15], 28, 31));
        dw[104] |= uint32_t(detail::u(Entry[3][4][0], 0, 3));
        dw[104] |= uint32_t(detail::u(Entry[3][4][1], 4, 7));
        dw[104] |= uint32_t(detail::u(Entry[3][4][2], 8, 11));
        dw[104] |= uint32_t(detail::u(Entry[3][4][3], 12, 15));
        dw[104] |= uint32_t(detail::u(Entry[3][4][4], 16, 19));
        dw[104] |= uint32_t(detail::u(Entry[3][4][5], 20, 23));
        dw[104] |= uint32_t(detail::u(Entry[3][4][6], 24, 27));
        dw[104] |= uint32_t(detail::u(Entry[3][4][7], 28, 31));
        dw[105] |= uint32_t(detail::u(Entry[3][4][8], 0, 3));
        dw[105] |= uint32_t(detail::u(Entry[3][4][9], 4, 7));
        dw[105] |= uint32_t(detail::u(Entry[3][4][10], 8, 11));
        dw[105] |= uint32_t(detail::u(Entry[3][4][11], 12, 15));
        dw[105] |= uint32_t(detail::u(Entry[3][4][12], 16, 19));
        dw[105] |= uint32_t(detail::u(Entry[3][4][13], 20, 23));
        dw[105] |= uint32_t(detail::u(Entry[3][4][14], 24, 27));
        dw[105] |= uint32_t(detail::u(Entry[3][4][15], 28, 31));
        dw[106] |= uint32_t(detail::u(Entry[3][5][0], 0, 3));
        dw[106] |= uint32_t(detail::u(Entry[3][5][1], 4, 7));
        dw[106] |= uint32_t(detail::u(Entry[3][5][2], 8, 11));
        dw[106] |= uint32_t(detail::u(Entry[3][5][3], 12, 15));
        dw[106] |= uint32_t(detail::u(Entry[3][5][4], 16, 19));
        dw[106] |= uint32_t(detail::u(Entry[3][5][5], 20, 23));
        dw[106] |= uint32_t(detail::u(Entry[3][5][6], 24, 27));
        dw[106] |= uint32_t(detail::u(Entry[3][5][7], 28, 31));
        dw[107] |= uint32_t(detail::u(Entry[3][5][8], 0, 3));
        dw[107] |= uint32_t(detail::u(Entry[3][5][9], 4, 7));
        dw[107] |= uint32_t(detail::u(Entry[3][5][10], 8, 11));
        dw[107] |= uint32_t(detail::u(Entry[3][5][11], 12, 15));
        dw[107] |= uint32_t(detail::u(Entry[3][5][12], 16, 19));
        dw[107] |= uint32_t(detail::u(Entry[3][5][13], 20, 23));
        dw[107] |= uint32_t(detail::u(Entry[3][5][14], 24, 27));
        dw[107] |= uint32_t(detail::u(Entry[3][5][15], 28, 31));
        dw[108] |= uint32_t(detail::u(Entry[3][6][0], 0, 3));
        dw[108] |= uint32_t(detail::u(Entry[3][6][1], 4, 7));
        dw[108] |= uint32_t(detail::u(Entry[3][6][2], 8, 11));
        dw[108] |= uint32_t(detail::u(Entry[3][6][3], 12, 15));
        dw[108] |= uint32_t(detail::u(Entry[3][6][4], 16, 19));
        dw[108] |= uint32_t(detail::u(Entry[3][6][5], 20, 23));
        dw[108] |= uint32_t(detail::u(Entry[3][6][6], 24, 27));
        dw[108] |= uint32_t(detail::u(Entry[3][6][7], 28, 31));
        dw[109] |= uint32_t(detail::u(Entry[3][6][8], 0, 3));
        dw[109] |= uint32_t(detail::u(Entry[3][6][9], 4, 7));
        dw[109] |= uint32_t(detail::u(Entry[3][6][10], 8, 11));
        dw[109] |= uint32_t(detail::u(Entry[3][6][11], 12, 15));
        dw[109] |= uint32_t(detail::u(Entry[3][6][12], 16, 19));
        dw[109] |= uint32_t(detail::u(Entry[3][6][13], 20, 23));
        dw[109] |= uint32_t(detail::u(Entry[3][6][14], 24, 27));
        dw[109] |= uint32_t(detail::u(Entry[3][6][15], 28, 31));
        dw[110] |= uint32_t(detail::u(Entry[3][7][0], 0, 3));
        dw[110] |= uint32_t(detail::u(Entry[3][7][1], 4, 7));
        dw[110] |= uint32_t(detail::u(Entry[3][7][2], 8, 11));
        dw[110] |= uint32_t(detail::u(Entry[3][7][3], 12, 15));
        dw[110] |= uint32_t(detail::u(Entry[3][7][4], 16, 19));
        dw[110] |= uint32_t(detail::u(Entry[3][7][5], 20, 23));
        dw[110] |= uint32_t(detail::u(Entry[3][7][6], 24, 27));
        dw[110] |= uint32_t(detail::u(Entry[3][7][7], 28, 31));
        dw[111] |= uint32_t(detail::u(Entry[3][7][8], 0, 3));
        dw[111] |= uint32_t(detail::u(Entry[3][7][9], 4, 7));
        dw[111] |= uint32_t(detail::u(Entry[3][7][10], 8, 11));
        dw[111] |= uint32_t(detail::u(Entry[3][7][11], 12, 15));
        dw[111] |= uint32_t(detail::u(Entry[3][7][12], 16, 19));
        dw[111] |= uint32_t(detail::u(Entry[3][7][13], 20, 23));
        dw[111] |= uint32_t(detail::u(Entry[3][7][14], 24, 27));
        dw[111] |= uint32_t(detail::u(Entry[3][7][15], 28, 31));
        dw[112] |= uint32_t(detail::u(Entry[3][8][0], 0, 3));
        dw[112] |= uint32_t(detail::u(Entry[3][8][1], 4, 7));
        dw[112] |= uint32_t(detail::u(Entry[3][8][2], 8, 11));
        dw[112] |= uint32_t(detail::u(Entry[3][8][3], 12, 15));
        dw[112] |= uint32_t(detail::u(Entry[3][8][4], 16, 19));
        dw[112] |= uint32_t(detail::u(Entry[3][8][5], 20, 23));
        dw[112] |= uint32_t(detail::u(Entry[3][8][6], 24, 27));
        dw[112] |= uint32_t(detail::u(Entry[3][8][7], 28, 31));
        dw[113] |= uint32_t(detail::u(Entry[3][8][8], 0, 3));
        dw[113] |= uint32_t(detail::u(Entry[3][8][9], 4, 7));
        dw[113] |= uint32_t(detail::u(Entry[3][8][10], 8, 11));
        dw[113] |= uint32_t(detail::u(Entry[3][8][11], 12, 15));
        dw[113] |= uint32_t(detail::u(Entry[3][8][12], 16, 19));
        dw[113] |= uint32_t(detail::u(Entry[3][8][13], 20, 23));
        dw[113] |= uint32_t(detail::u(Entry[3][8][14], 24, 27));
        dw[113] |= uint32_t(detail::u(Entry[3][8][15], 28, 31));
        dw[114] |= uint32_t(detail::u(Entry[3][9][0], 0, 3));
        dw[114] |= uint32_t(detail::u(Entry[3][9][1], 4, 7));
        dw[114] |= uint32_t(detail::u(Entry[3][9][2], 8, 11));
        dw[114] |= uint32_t(detail::u(Entry[3][9][3], 12, 15));
        dw[114] |= uint32_t(detail::u(Entry[3][9][4], 16, 19));
        dw[114] |= uint32_t(detail::u(Entry[3][9][5], 20, 23));
        dw[114] |= uint32_t(detail::u(Entry[3][9][6], 24, 27));
        dw[114] |= uint32_t(detail::u(Entry[3][9][7], 28, 31));
        dw[115] |= uint32_t(detail::u(Entry[3][9][8], 0, 3));
        dw[115] |= uint32_t(detail::u(Entry[3][9][9], 4, 7));
        dw[115] |= uint32_t(detail::u(Entry[3][9][10], 8, 11));
        dw[115] |= uint32_t(detail::u(Entry[3][9][11], 12, 15));
        dw[115] |= uint32_t(detail::u(Entry[3][9][12], 16, 19));
        dw[115] |= uint32_t(detail::u(Entry[3][9][13], 20, 23));
        dw[115] |= uint32_t(detail::u(Entry[3][9][14], 24, 27));
        dw[115] |= uint32_t(detail::u(Entry[3][9][15], 28, 31));
        dw[116] |= uint32_t(detail::u(Entry[3][10][0], 0, 3));
        dw[116] |= uint32_t(detail::u(Entry[3][10][1], 4, 7));
        dw[116] |= uint32_t(detail::u(Entry[3][10][2], 8, 11));
        dw[116] |= uint32_t(detail::u(Entry[3][10][3], 12, 15));
        dw[116] |= uint32_t(detail::u(Entry[3][10][4], 16, 19));
        dw[116] |= uint32_t(detail::u(Entry[3][10][5], 20, 23));
        dw[116] |= uint32_t(detail::u(Entry[3][10][6], 24, 27));
        dw[116] |= uint32_t(detail::u(Entry[3][10][7], 28, 31));
        dw[117] |= uint32_t(detail::u(Entry[3][10][8], 0, 3));
        dw[117] |= uint32_t(detail::u(Entry[3][10][9], 4, 7));
        dw[117] |= uint32_t(detail::u(Entry[3][10][10], 8, 11));
        dw[117] |= uint32_t(detail::u(Entry[3][10][11], 12, 15));
        dw[117] |= uint32_t(detail::u(Entry[3][10][12], 16, 19));
        dw[117] |= uint32_t(detail::u(Entry[3][10][13], 20, 23));
        dw[117] |= uint32_t(detail::u(Entry[3][10][14], 24, 27));
        dw[117] |= uint32_t(detail::u(Entry[3][10][15], 28, 31));
        dw[118] |= uint32_t(detail::u(Entry[3][11][0], 0, 3));
        dw[118] |= uint32_t(detail::u(Entry[3][11][1], 4, 7));
        dw[118] |= uint32_t(detail::u(Entry[3][11][2], 8, 11));
        dw[118] |= uint32_t(detail::u(Entry[3][11][3], 12, 15));
        dw[118] |= uint32_t(detail::u(Entry[3][11][4], 16, 19));
        dw[118] |= uint32_t(detail::u(Entry[3][11][5], 20, 23));
        dw[118] |= uint32_t(detail::u(Entry[3][11][6], 24, 27));
        dw[118] |= uint32_t(detail::u(Entry[3][11][7], 28, 31));
        dw[119] |= uint32_t(detail::u(Entry[3][11][8], 0, 3));
        dw[119] |= uint32_t(detail::u(Entry[3][11][9], 4, 7));
        dw[119] |= uint32_t(detail::u(Entry[3][11][10], 8, 11));
        dw[119] |= uint32_t(detail::u(Entry[3][11][11], 12, 15));
        dw[119] |= uint32_t(detail::u(Entry[3][11][12], 16, 19));
        dw[119] |= uint32_t(detail::u(Entry[3][11][13], 20, 23));
        dw[119] |= uint32_t(detail::u(Entry[3][11][14], 24, 27));
        dw[119] |= uint32_t(detail::u(Entry[3][11][15], 28, 31));
        dw[120] |= uint32_t(detail::u(Entry[3][12][0], 0, 3));
        dw[120] |= uint32_t(detail::u(Entry[3][12][1], 4, 7));
        dw[120] |= uint32_t(detail::u(Entry[3][12][2], 8, 11));
        dw[120] |= uint32_t(detail::u(Entry[3][12][3], 12, 15));
        dw[120] |= uint32_t(detail::u(Entry[3][12][4], 16, 19));
        dw[120] |= uint32_t(detail::u(Entry[3][12][5], 20, 23));
        dw[120] |= uint32_t(detail::u(Entry[3][12][6], 24, 27));
        dw[120] |= uint32_t(detail::u(Entry[3][12][7], 28, 31));
        dw[121] |= uint32_t(detail::u(Entry[3][12][8], 0, 3));
        dw[121] |= uint32_t(detail::u(Entry[3][12][9], 4, 7));
        dw[121] |= uint32_t(detail::u(Entry[3][12][10], 8, 11));
        dw[121] |= uint32_t(detail::u(Entry[3][12][11], 12, 15));
        dw[121] |= uint32_t(detail::u(Entry[3][12][12], 16, 19));
        dw[121] |= uint32_t(detail::u(Entry[3][12][13], 20, 23));
        dw[121] |= uint32_t(detail::u(Entry[3][12][14], 24, 27));
        dw[121] |= uint32_t(detail::u(Entry[3][12][15], 28, 31));
        dw[122] |= uint32_t(detail::u(Entry[3][13][0], 0, 3));
        dw[122] |= uint32_t(detail::u(Entry[3][13][1], 4, 7));
        dw[122] |= uint32_t(detail::u(Entry[3][13][2], 8, 11));
        dw[122] |= uint32_t(detail::u(Entry[3][13][3], 12, 15));
        dw[122] |= uint32_t(detail::u(Entry[3][13][4], 16, 19));
        dw[122] |= uint32_t(detail::u(Entry[3][13][5], 20, 23));
        dw[122] |= uint32_t(detail::u(Entry[3][13][6], 24, 27));
        dw[122] |= uint32_t(detail::u(Entry[3][13][7], 28, 31));
        dw[123] |= uint32_t(detail::u(Entry[3][13][8], 0, 3));
        dw[123] |= uint32_t(detail::u(Entry[3][13][9], 4, 7));
        dw[123] |= uint32_t(detail::u(Entry[3][13][10], 8, 11));
        dw[123] |= uint32_t(detail::u(Entry[3][13][11], 12, 15));
        dw[123] |= uint32_t(detail::u(Entry[3][13][12], 16, 19));
        dw[123] |= uint32_t(detail::u(Entry[3][13][13], 20, 23));
        dw[123] |= uint32_t(detail::u(Entry[3][13][14], 24, 27));
        dw[123] |= uint32_t(detail::u(Entry[3][13][15], 28, 31));
        dw[124] |= uint32_t(detail::u(Entry[3][14][0], 0, 3));
        dw[124] |= uint32_t(detail::u(Entry[3][14][1], 4, 7));
        dw[124] |= uint32_t(detail::u(Entry[3][14][2], 8, 11));
        dw[124] |= uint32_t(detail::u(Entry[3][14][3], 12, 15));
        dw[124] |= uint32_t(detail::u(Entry[3][14][4], 16, 19));
        dw[124] |= uint32_t(detail::u(Entry[3][14][5], 20, 23));
        dw[124] |= uint32_t(detail::u(Entry[3][14][6], 24, 27));
        dw[124] |= uint32_t(detail::u(Entry[3][14][7], 28, 31));
        dw[125] |= uint32_t(detail::u(Entry[3][14][8], 0, 3));
        dw[125] |= uint32_t(detail::u(Entry[3][14][9], 4, 7));
        dw[125] |= uint32_t(detail::u(Entry[3][14][10], 8, 11));
        dw[125] |= uint32_t(detail::u(Entry[3][14][11], 12, 15));
        dw[125] |= uint32_t(detail::u(Entry[3][14][12], 16, 19));
        dw[125] |= uint32_t(detail::u(Entry[3][14][13], 20, 23));
        dw[125] |= uint32_t(detail::u(Entry[3][14][14], 24, 27));
        dw[125] |= uint32_t(detail::u(Entry[3][14][15], 28, 31));
        dw[126] |= uint32_t(detail::u(Entry[3][15][0], 0, 3));
        dw[126] |= uint32_t(detail::u(Entry[3][15][1], 4, 7));
        dw[126] |= uint32_t(detail::u(Entry[3][15][2], 8, 11));
        dw[126] |= uint32_t(detail::u(Entry[3][15][3], 12, 15));
        dw[126] |= uint32_t(detail::u(Entry[3][15][4], 16, 19));
        dw[126] |= uint32_t(detail::u(Entry[3][15][5], 20, 23));
        dw[126] |= uint32_t(detail::u(Entry[3][15][6], 24, 27));
        dw[126] |= uint32_t(detail::u(Entry[3][15][7], 28, 31));
        dw[127] |= uint32_t(detail::u(Entry[3][15][8], 0, 3));
        dw[127] |= uint32_t(detail::u(Entry[3][15][9], 4, 7));
        dw[127] |= uint32_t(detail::u(Entry[3][15][10], 8, 11));
        dw[127] |= uint32_t(detail::u(Entry[3][15][11], 12, 15));
        dw[127] |= uint32_t(detail::u(Entry[3][15][12], 16, 19));
        dw[127] |= uint32_t(detail::u(Entry[3][15][13], 20, 23));
        dw[127] |= uint32_t(detail::u(Entry[3][15][14], 24, 27));
        dw[127] |= uint32_t(detail::u(Entry[3][15][15], 28, 31));
        dw[128] |= uint32_t(detail::u(Entry[4][0][0], 0, 3));
        dw[128] |= uint32_t(detail::u(Entry[4][0][1], 4, 7));
        dw[128] |= uint32_t(detail::u(Entry[4][0][2], 8, 11));
        dw[128] |= uint32_t(detail::u(Entry[4][0][3], 12, 15));
        dw[128] |= uint32_t(detail::u(Entry[4][0][4], 16, 19));
        dw[128] |= uint32_t(detail::u(Entry[4][0][5], 20, 23));
        dw[128] |= uint32_t(detail::u(Entry[4][0][6], 24, 27));
        dw[128] |= uint32_t(detail::u(Entry[4][0][7], 28, 31));
        dw[129] |= uint32_t(detail::u(Entry[4][0][8], 0, 3));
        dw[129] |= uint32_t(detail::u(Entry[4][0][9], 4, 7));
        dw[129] |= uint32_t(detail::u(Entry[4][0][10], 8, 11));
        dw[129] |= uint32_t(detail::u(Entry[4][0][11], 12, 15));
        dw[129] |= uint32_t(detail::u(Entry[4][0][12], 16, 19));
        dw[129] |= uint32_t(detail::u(Entry[4][0][13], 20, 23));
        dw[129] |= uint32_t(detail::u(Entry[4][0][14], 24, 27));
        dw[129] |= uint32_t(detail::u(Entry[4][0][15], 28, 31));
        dw[130] |= uint32_t(detail::u(Entry[4][1][0], 0, 3));
        dw[130] |= uint32_t(detail::u(Entry[4][1][1], 4, 7));
        dw[130] |= uint32_t(detail::u(Entry[4][1][2], 8, 11));
        dw[130] |= uint32_t(detail::u(Entry[4][1][3], 12, 15));
        dw[130] |= uint32_t(detail::u(Entry[4][1][4], 16, 19));
        dw[130] |= uint32_t(detail::u(Entry[4][1][5], 20, 23));
        dw[130] |= uint32_t(detail::u(Entry[4][1][6], 24, 27));
        dw[130] |= uint32_t(detail::u(Entry[4][1][7], 28, 31));
        dw[131] |= uint32_t(detail::u(Entry[4][1][8], 0, 3));
        dw[131] |= uint32_t(detail::u(Entry[4][1][9], 4, 7));
        dw[131] |= uint32_t(detail::u(Entry[4][1][10], 8, 11));
        dw[131] |= uint32_t(detail::u(Entry[4][1][11], 12, 15));
        dw[131] |= uint32_t(detail::u(Entry[4][1][12], 16, 19));
        dw[131] |= uint32_t(detail::u(Entry[4][1][13], 20, 23));
        dw[131] |= uint32_t(detail::u(Entry[4][1][14], 24, 27));
        dw[131] |= uint32_t(detail::u(Entry[4][1][15], 28, 31));
        dw[132] |= uint32_t(detail::u(Entry[4][2][0], 0, 3));
        dw[132] |= uint32_t(detail::u(Entry[4][2][1], 4, 7));
        dw[132] |= uint32_t(detail::u(Entry[4][2][2], 8, 11));
        dw[132] |= uint32_t(detail::u(Entry[4][2][3], 12, 15));
        dw[132] |= uint32_t(detail::u(Entry[4][2][4], 16, 19));
        dw[132] |= uint32_t(detail::u(Entry[4][2][5], 20, 23));
        dw[132] |= uint32_t(detail::u(Entry[4][2][6], 24, 27));
        dw[132] |= uint32_t(detail::u(Entry[4][2][7], 28, 31));
        dw[133] |= uint32_t(detail::u(Entry[4][2][8], 0, 3));
        dw[133] |= uint32_t(detail::u(Entry[4][2][9], 4, 7));
        dw[133] |= uint32_t(detail::u(Entry[4][2][10], 8, 11));
        dw[133] |= uint32_t(detail::u(Entry[4][2][11], 12, 15));
        dw[133] |= uint32_t(detail::u(Entry[4][2][12], 16, 19));
        dw[133] |= uint32_t(detail::u(Entry[4][2][13], 20, 23));
        dw[133] |= uint32_t(detail::u(Entry[4][2][14], 24, 27));
        dw[133] |= uint32_t(detail::u(Entry[4][2][15], 28, 31));
        dw[134] |= uint32_t(detail::u(Entry[4][3][0], 0, 3));
        dw[134] |= uint32_t(detail::u(Entry[4][3][1], 4, 7));
        dw[134] |= uint32_t(detail::u(Entry[4][3][2], 8, 11));
        dw[134] |= uint32_t(detail::u(Entry[4][3][3], 12, 15));
        dw[134] |= uint32_t(detail::u(Entry[4][3][4], 16, 19));
        dw[134] |= uint32_t(detail::u(Entry[4][3][5], 20, 23));
        dw[134] |= uint32_t(detail::u(Entry[4][3][6], 24, 27));
        dw[134] |= uint32_t(detail::u(Entry[4][3][7], 28, 31));
        dw[135] |= uint32_t(detail::u(Entry[4][3][8], 0, 3));
        dw[135] |= uint32_t(detail::u(Entry[4][3][9], 4, 7));
        dw[135] |= uint32_t(detail::u(Entry[4][3][10], 8, 11));
        dw[135] |= uint32_t(detail::u(Entry[4][3][11], 12, 15));
        dw[135] |= uint32_t(detail::u(Entry[4][3][12], 16, 19));
        dw[135] |= uint32_t(detail::u(Entry[4][3][13], 20, 23));
        dw[135] |= uint32_t(detail::u(Entry[4][3][14], 24, 27));
        dw[135] |= uint32_t(detail::u(Entry[4][3][15], 28, 31));
        dw[136] |= uint32_t(detail::u(Entry[4][4][0], 0, 3));
        dw[136] |= uint32_t(detail::u(Entry[4][4][1], 4, 7));
        dw[136] |= uint32_t(detail::u(Entry[4][4][2], 8, 11));
        dw[136] |= uint32_t(detail::u(Entry[4][4][3], 12, 15));
        dw[136] |= uint32_t(detail::u(Entry[4][4][4], 16, 19));
        dw[136] |= uint32_t(detail::u(Entry[4][4][5], 20, 23));
        dw[136] |= uint32_t(detail::u(Entry[4][4][6], 24, 27));
        dw[136] |= uint32_t(detail::u(Entry[4][4][7], 28, 31));
        dw[137] |= uint32_t(detail::u(Entry[4][4][8], 0, 3));
        dw[137] |= uint32_t(detail::u(Entry[4][4][9], 4, 7));
        dw[137] |= uint32_t(detail::u(Entry[4][4][10], 8, 11));
        dw[137] |= uint32_t(detail::u(Entry[4][4][11], 12, 15));
        dw[137] |= uint32_t(detail::u(Entry[4][4][12], 16, 19));
        dw[137] |= uint32_t(detail::u(Entry[4][4][13], 20, 23));
        dw[137] |= uint32_t(detail::u(Entry[4][4][14], 24, 27));
        dw[137] |= uint32_t(detail::u(Entry[4][4][15], 28, 31));
        dw[138] |= uint32_t(detail::u(Entry[4][5][0], 0, 3));
        dw[138] |= uint32_t(detail::u(Entry[4][5][1], 4, 7));
        dw[138] |= uint32_t(detail::u(Entry[4][5][2], 8, 11));
        dw[138] |= uint32_t(detail::u(Entry[4][5][3], 12, 15));
        dw[138] |= uint32_t(detail::u(Entry[4][5][4], 16, 19));
        dw[138] |= uint32_t(detail::u(Entry[4][5][5], 20, 23));
        dw[138] |= uint32_t(detail::u(Entry[4][5][6], 24, 27));
        dw[138] |= uint32_t(detail::u(Entry[4][5][7], 28, 31));
        dw[139] |= uint32_t(detail::u(Entry[4][5][8], 0, 3));
        dw[139] |= uint32_t(detail::u(Entry[4][5][9], 4, 7));
        dw[139] |= uint32_t(detail::u(Entry[4][5][10], 8, 11));
        dw[139] |= uint32_t(detail::u(Entry[4][5][11], 12, 15));
        dw[139] |= uint32_t(detail::u(Entry[4][5][12], 16, 19));
        dw[139] |= uint32_t(detail::u(Entry[4][5][13], 20, 23));
        dw[139] |= uint32_t(detail::u(Entry[4][5][14], 24, 27));
        dw[139] |= uint32_t(detail::u(Entry[4][5][15], 28, 31));
        dw[140] |= uint32_t(detail::u(Entry[4][6][0], 0, 3));
        dw[140] |= uint32_t(detail::u(Entry[4][6][1], 4, 7));
        dw[140] |= uint32_t(detail::u(Entry[4][6][2], 8, 11));
        dw[140] |= uint32_t(detail::u(Entry[4][6][3], 12, 15));
        dw[140] |= uint32_t(detail::u(Entry[4][6][4], 16, 19));
        dw[140] |= uint32_t(detail::u(Entry[4][6][5], 20, 23));
        dw[140] |= uint32_t(detail::u(Entry[4][6][6], 24, 27));
        dw[140] |= uint32_t(detail::u(Entry[4][6][7], 28, 31));
        dw[141] |= uint32_t(detail::u(Entry[4][6][8], 0, 3));
        dw[141] |= uint32_t(detail::u(Entry[4][6][9], 4, 7));
        dw[141] |= uint32_t(detail::u(Entry[4][6][10], 8, 11));
        dw[141] |= uint32_t(detail::u(Entry[4][6][11], 12, 15));
        dw[141] |= uint32_t(detail::u(Entry[4][6][12], 16, 19));
        dw[141] |= uint32_t(detail::u(Entry[4][6][13], 20, 23));
        dw[141] |= uint32_t(detail::u(Entry[4][6][14], 24, 27));
        dw[141] |= uint32_t(detail::u(Entry[4][6][15], 28, 31));
        dw[142] |= uint32_t(detail::u(Entry[4][7][0], 0, 3));
        dw[142] |= uint32_t(detail::u(Entry[4][7][1], 4, 7));
        dw[142] |= uint32_t(detail::u(Entry[4][7][2], 8, 11));
        dw[142] |= uint32_t(detail::u(Entry[4][7][3], 12, 15));
        dw[142] |= uint32_t(detail::u(Entry[4][7][4], 16, 19));
        dw[142] |= uint32_t(detail::u(Entry[4][7][5], 20, 23));
        dw[142] |= uint32_t(detail::u(Entry[4][7][6], 24, 27));
        dw[142] |= uint32_t(detail::u(Entry[4][7][7], 28, 31));
        dw[143] |= uint32_t(detail::u(Entry[4][7][8], 0, 3));
        dw[143] |= uint32_t(detail::u(Entry[4][7][9], 4, 7));
        dw[143] |= uint32_t(detail::u(Entry[4][7][10], 8, 11));
        dw[143] |= uint32_t(detail::u(Entry[4][7][11], 12, 15));
        dw[143] |= uint32_t(detail::u(Entry[4][7][12], 16, 19));
        dw[143] |= uint32_t(detail::u(Entry[4][7][13], 20, 23));
        dw[143] |= uint32_t(detail::u(Entry[4][7][14], 24, 27));
        dw[143] |= uint32_t(detail::u(Entry[4][7][15], 28, 31));
        dw[144] |= uint32_t(detail::u(Entry[4][8][0], 0, 3));
        dw[144] |= uint32_t(detail::u(Entry[4][8][1], 4, 7));
        dw[144] |= uint32_t(detail::u(Entry[4][8][2], 8, 11));
        dw[144] |= uint32_t(detail::u(Entry[4][8][3], 12, 15));
        dw[144] |= uint32_t(detail::u(Entry[4][8][4], 16, 19));
        dw[144] |= uint32_t(detail::u(Entry[4][8][5], 20, 23));
        dw[144] |= uint32_t(detail::u(Entry[4][8][6], 24, 27));
        dw[144] |= uint32_t(detail::u(Entry[4][8][7], 28, 31));
        dw[145] |= uint32_t(detail::u(Entry[4][8][8], 0, 3));
        dw[145] |= uint32_t(detail::u(Entry[4][8][9], 4, 7));
        dw[145] |= uint32_t(detail::u(Entry[4][8][10], 8, 11));
        dw[145] |= uint32_t(detail::u(Entry[4][8][11], 12, 15));
        dw[145] |= uint32_t(detail::u(Entry[4][8][12], 16, 19));
        dw[145] |= uint32_t(detail::u(Entry[4][8][13], 20, 23));
        dw[145] |= uint32_t(detail::u(Entry[4][8][14], 24, 27));
        dw[145] |= uint32_t(detail::u(Entry[4][8][15], 28, 31));
        dw[146] |= uint32_t(detail::u(Entry[4][9][0], 0, 3));
        dw[146] |= uint32_t(detail::u(Entry[4][9][1], 4, 7));
        dw[146] |= uint32_t(detail::u(Entry[4][9][2], 8, 11));
        dw[146] |= uint32_t(detail::u(Entry[4][9][3], 12, 15));
        dw[146] |= uint32_t(detail::u(Entry[4][9][4], 16, 19));
        dw[146] |= uint32_t(detail::u(Entry[4][9][5], 20, 23));
        dw[146] |= uint32_t(detail::u(Entry[4][9][6], 24, 27));
        dw[146] |= uint32_t(detail::u(Entry[4][9][7], 28, 31));
        dw[147] |= uint32_t(detail::u(Entry[4][9][8], 0, 3));
        dw[147] |= uint32_t(detail::u(Entry[4][9][9], 4, 7));
        dw[147] |= uint32_t(detail::u(Entry[4][9][10], 8, 11));
        dw[147] |= uint32_t(detail::u(Entry[4][9][11], 12, 15));
        dw[147] |= uint32_t(detail::u(Entry[4][9][12], 16, 19));
        dw[147] |= uint32_t(detail::u(Entry[4][9][13], 20, 23));
        dw[147] |= uint32_t(detail::u(Entry[4][9][14], 24, 27));
        dw[147] |= uint32_t(detail::u(Entry[4][9][15], 28, 31));
        dw[148] |= uint32_t(detail::u(Entry[4][10][0], 0, 3));
        dw[148] |= uint32_t(detail::u(Entry[4][10][1], 4, 7));
        dw[148] |= uint32_t(detail::u(Entry[4][10][2], 8, 11));
        dw[148] |= uint32_t(detail::u(Entry[4][10][3], 12, 15));
        dw[148] |= uint32_t(detail::u(Entry[4][10][4], 16, 19));
        dw[148] |= uint32_t(detail::u(Entry[4][10][5], 20, 23));
        dw[148] |= uint32_t(detail::u(Entry[4][10][6], 24, 27));
        dw[148] |= uint32_t(detail::u(Entry[4][10][7], 28, 31));
        dw[149] |= uint32_t(detail::u(Entry[4][10][8], 0, 3));
        dw[149] |= uint32_t(detail::u(Entry[4][10][9], 4, 7));
        dw[149] |= uint32_t(detail::u(Entry[4][10][10], 8, 11));
        dw[149] |= uint32_t(detail::u(Entry[4][10][11], 12, 15));
        dw[149] |= uint32_t(detail::u(Entry[4][10][12], 16, 19));
        dw[149] |= uint32_t(detail::u(Entry[4][10][13], 20, 23));
        dw[149] |= uint32_t(detail::u(Entry[4][10][14], 24, 27));
        dw[149] |= uint32_t(detail::u(Entry[4][10][15], 28, 31));
        dw[150] |= uint32_t(detail::u(Entry[4][11][0], 0, 3));
        dw[150] |= uint32_t(detail::u(Entry[4][11][1], 4, 7));
        dw[150] |= uint32_t(detail::u(Entry[4][11][2], 8, 11));
        dw[150] |= uint32_t(detail::u(Entry[4][11][3], 12, 15));
        dw[150] |= uint32_t(detail::u(Entry[4][11][4], 16, 19));
        dw[150] |= uint32_t(detail::u(Entry[4][11][5], 20, 23));
        dw[150] |= uint32_t(detail::u(Entry[4][11][6], 24, 27));
        dw[150] |= uint32_t(detail::u(Entry[4][11][7], 28, 31));
        dw[151] |= uint32_t(detail::u(Entry[4][11][8], 0, 3));
        dw[151] |= uint32_t(detail::u(Entry[4][11][9], 4, 7));
        dw[151] |= uint32_t(detail::u(Entry[4][11][10], 8, 11));
        dw[151] |= uint32_t(detail::u(Entry[4][11][11], 12, 15));
        dw[151] |= uint32_t(detail::u(Entry[4][11][12], 16, 19));
        dw[151] |= uint32_t(detail::u(Entry[4][11][13], 20, 23));
        dw[151] |= uint32_t(detail::u(Entry[4][11][14], 24, 27));
        dw[151] |= uint32_t(detail::u(Entry[4][11][15], 28, 31));
        dw[152] |= uint32_t(detail::u(Entry[4][12][0], 0, 3));
        dw[152] |= uint32_t(detail::u(Entry[4][12][1], 4, 7));
        dw[152] |= uint32_t(detail::u(Entry[4][12][2], 8, 11));
        dw[152] |= uint32_t(detail::u(Entry[4][12][3], 12, 15));
        dw[152] |= uint32_t(detail::u(Entry[4][12][4], 16, 19));
        dw[152] |= uint32_t(detail::u(Entry[4][12][5], 20, 23));
        dw[152] |= uint32_t(detail::u(Entry[4][12][6], 24, 27));
        dw[152] |= uint32_t(detail::u(Entry[4][12][7], 28, 31));
        dw[153] |= uint32_t(detail::u(Entry[4][12][8], 0, 3));
        dw[153] |= uint32_t(detail::u(Entry[4][12][9], 4, 7));
        dw[153] |= uint32_t(detail::u(Entry[4][12][10], 8, 11));
        dw[153] |= uint32_t(detail::u(Entry[4][12][11], 12, 15));
        dw[153] |= uint32_t(detail::u(Entry[4][12][12], 16, 19));
        dw[153] |= uint32_t(detail::u(Entry[4][12][13], 20, 23));
        dw[153] |= uint32_t(detail::u(Entry[4][12][14], 24, 27));
        dw[153] |= uint32_t(detail::u(Entry[4][12][15], 28, 31));
        dw[154] |= uint32_t(detail::u(Entry[4][13][0], 0, 3));
        dw[154] |= uint32_t(detail::u(Entry[4][13][1], 4, 7));
        dw[154] |= uint32_t(detail::u(Entry[4][13][2], 8, 11));
        dw[154] |= uint32_t(detail::u(Entry[4][13][3], 12, 15));
        dw[154] |= uint32_t(detail::u(Entry[4][13][4], 16, 19));
        dw[154] |= uint32_t(detail::u(Entry[4][13][5], 20, 23));
        dw[154] |= uint32_t(detail::u(Entry[4][13][6], 24, 27));
        dw[154] |= uint32_t(detail::u(Entry[4][13][7], 28, 31));
        dw[155] |= uint32_t(detail::u(Entry[4][13][8], 0, 3));
        dw[155] |= uint32_t(detail::u(Entry[4][13][9], 4, 7));
        dw[155] |= uint32_t(detail::u(Entry[4][13][10], 8, 11));
        dw[155] |= uint32_t(detail::u(Entry[4][13][11], 12, 15));
        dw[155] |= uint32_t(detail::u(Entry[4][13][12], 16, 19));
        dw[155] |= uint32_t(detail::u(Entry[4][13][13], 20, 23));
        dw[155] |= uint32_t(detail::u(Entry[4][13][14], 24, 27));
        dw[155] |= uint32_t(detail::u(Entry[4][13][15], 28, 31));
        dw[156] |= uint32_t(detail::u(Entry[4][14][0], 0, 3));
        dw[156] |= uint32_t(detail::u(Entry[4][14][1], 4, 7));
        dw[156] |= uint32_t(detail::u(Entry[4][14][2], 8, 11));
        dw[156] |= uint32_t(detail::u(Entry[4][14][3], 12, 15));
        dw[156] |= uint32_t(detail::u(Entry[4][14][4], 16, 19));
        dw[156] |= uint32_t(detail::u(Entry[4][14][5], 20, 23));
        dw[156] |= uint32_t(detail::u(Entry[4][14][6], 24, 27));
        dw[156] |= uint32_t(detail::u(Entry[4][14][7], 28, 31));
        dw[157] |= uint32_t(detail::u(Entry[4][14][8], 0, 3));
        dw[157] |= uint32_t(detail::u(Entry[4][14][9], 4, 7));
        dw[157] |= uint32_t(detail::u(Entry[4][14][10], 8, 11));
        dw[157] |= uint32_t(detail::u(Entry[4][14][11], 12, 15));
        dw[157] |= uint32_t(detail::u(Entry[4][14][12], 16, 19));
        dw[157] |= uint32_t(detail::u(Entry[4][14][13], 20, 23));
        dw[157] |= uint32_t(detail::u(Entry[4][14][14], 24, 27));
        dw[157] |= uint32_t(detail::u(Entry[4][14][15], 28, 31));
        dw[158] |= uint32_t(detail::u(Entry[4][15][0], 0, 3));
        dw[158] |= uint32_t(detail::u(Entry[4][15][1], 4, 7));
        dw[158] |= uint32_t(detail::u(Entry[4][15][2], 8, 11));
        dw[158] |= uint32_t(detail::u(Entry[4][15][3], 12, 15));
        dw[158] |= uint32_t(detail::u(Entry[4][15][4], 16, 19));
        dw[158] |= uint32_t(detail::u(Entry[4][15][5], 20, 23));
        dw[158] |= uint32_t(detail::u(Entry[4][15][6], 24, 27));
        dw[158] |= uint32_t(detail::u(Entry[4][15][7], 28, 31));
        dw[159] |= uint32_t(detail::u(Entry[4][15][8], 0, 3));
        dw[159] |= uint32_t(detail::u(Entry[4][15][9], 4, 7));
        dw[159] |= uint32_t(detail::u(Entry[4][15][10], 8, 11));
        dw[159] |= uint32_t(detail::u(Entry[4][15][11], 12, 15));
        dw[159] |= uint32_t(detail::u(Entry[4][15][12], 16, 19));
        dw[159] |= uint32_t(detail::u(Entry[4][15][13], 20, 23));
        dw[159] |= uint32_t(detail::u(Entry[4][15][14], 24, 27));
        dw[159] |= uint32_t(detail::u(Entry[4][15][15], 28, 31));
        dw[160] |= uint32_t(detail::u(Entry[5][0][0], 0, 3));
        dw[160] |= uint32_t(detail::u(Entry[5][0][1], 4, 7));
        dw[160] |= uint32_t(detail::u(Entry[5][0][2], 8, 11));
        dw[160] |= uint32_t(detail::u(Entry[5][0][3], 12, 15));
        dw[160] |= uint32_t(detail::u(Entry[5][0][4], 16, 19));
        dw[160] |= uint32_t(detail::u(Entry[5][0][5], 20, 23));
        dw[160] |= uint32_t(detail::u(Entry[5][0][6], 24, 27));
        dw[160] |= uint32_t(detail::u(Entry[5][0][7], 28, 31));
        dw[161] |= uint32_t(detail::u(Entry[5][0][8], 0, 3));
        dw[161] |= uint32_t(detail::u(Entry[5][0][9], 4, 7));
        dw[161] |= uint32_t(detail::u(Entry[5][0][10], 8, 11));
        dw[161] |= uint32_t(detail::u(Entry[5][0][11], 12, 15));
        dw[161] |= uint32_t(detail::u(Entry[5][0][12], 16, 19));
        dw[161] |= uint32_t(detail::u(Entry[5][0][13], 20, 23));
        dw[161] |= uint32_t(detail::u(Entry[5][0][14], 24, 27));
        dw[161] |= uint32_t(detail::u(Entry[5][0][15], 28, 31));
        dw[162] |= uint32_t(detail::u(Entry[5][1][0], 0, 3));
        dw[162] |= uint32_t(detail::u(Entry[5][1][1], 4, 7));
        dw[162] |= uint32_t(detail::u(Entry[5][1][2], 8, 11));
        dw[162] |= uint32_t(detail::u(Entry[5][1][3], 12, 15));
        dw[162] |= uint32_t(detail::u(Entry[5][1][4], 16, 19));
        dw[162] |= uint32_t(detail::u(Entry[5][1][5], 20, 23));
        dw[162] |= uint32_t(detail::u(Entry[5][1][6], 24, 27));
        dw[162] |= uint32_t(detail::u(Entry[5][1][7], 28, 31));
        dw[163] |= uint32_t(detail::u(Entry[5][1][8], 0, 3));
        dw[163] |= uint32_t(detail::u(Entry[5][1][9], 4, 7));
        dw[163] |= uint32_t(detail::u(Entry[5][1][10], 8, 11));
        dw[163] |= uint32_t(detail::u(Entry[5][1][11], 12, 15));
        dw[163] |= uint32_t(detail::u(Entry[5][1][12], 16, 19));
        dw[163] |= uint32_t(detail::u(Entry[5][1][13], 20, 23));
        dw[163] |= uint32_t(detail::u(Entry[5][1][14], 24, 27));
        dw[163] |= uint32_t(detail::u(Entry[5][1][15], 28, 31));
        dw[164] |= uint32_t(detail::u(Entry[5][2][0], 0, 3));
        dw[164] |= uint32_t(detail::u(Entry[5][2][1], 4, 7));
        dw[164] |= uint32_t(detail::u(Entry[5][2][2], 8, 11));
        dw[164] |= uint32_t(detail::u(Entry[5][2][3], 12, 15));
        dw[164] |= uint32_t(detail::u(Entry[5][2][4], 16, 19));
        dw[164] |= uint32_t(detail::u(Entry[5][2][5], 20, 23));
        dw[164] |= uint32_t(detail::u(Entry[5][2][6], 24, 27));
        dw[164] |= uint32_t(detail::u(Entry[5][2][7], 28, 31));
        dw[165] |= uint32_t(detail::u(Entry[5][2][8], 0, 3));
        dw[165] |= uint32_t(detail::u(Entry[5][2][9], 4, 7));
        dw[165] |= uint32_t(detail::u(Entry[5][2][10], 8, 11));
        dw[165] |= uint32_t(detail::u(Entry[5][2][11], 12, 15));
        dw[165] |= uint32_t(detail::u(Entry[5][2][12], 16, 19));
        dw[165] |= uint32_t(detail::u(Entry[5][2][13], 20, 23));
        dw[165] |= uint32_t(detail::u(Entry[5][2][14], 24, 27));
        dw[165] |= uint32_t(detail::u(Entry[5][2][15], 28, 31));
        dw[166] |= uint32_t(detail::u(Entry[5][3][0], 0, 3));
        dw[166] |= uint32_t(detail::u(Entry[5][3][1], 4, 7));
        dw[166] |= uint32_t(detail::u(Entry[5][3][2], 8, 11));
        dw[166] |= uint32_t(detail::u(Entry[5][3][3], 12, 15));
        dw[166] |= uint32_t(detail::u(Entry[5][3][4], 16, 19));
        dw[166] |= uint32_t(detail::u(Entry[5][3][5], 20, 23));
        dw[166] |= uint32_t(detail::u(Entry[5][3][6], 24, 27));
        dw[166] |= uint32_t(detail::u(Entry[5][3][7], 28, 31));
        dw[167] |= uint32_t(detail::u(Entry[5][3][8], 0, 3));
        dw[167] |= uint32_t(detail::u(Entry[5][3][9], 4, 7));
        dw[167] |= uint32_t(detail::u(Entry[5][3][10], 8, 11));
        dw[167] |= uint32_t(detail::u(Entry[5][3][11], 12, 15));
        dw[167] |= uint32_t(detail::u(Entry[5][3][12], 16, 19));
        dw[167] |= uint32_t(detail::u(Entry[5][3][13], 20, 23));
        dw[167] |= uint32_t(detail::u(Entry[5][3][14], 24, 27));
        dw[167] |= uint32_t(detail::u(Entry[5][3][15], 28, 31));
        dw[168] |= uint32_t(detail::u(Entry[5][4][0], 0, 3));
        dw[168] |= uint32_t(detail::u(Entry[5][4][1], 4, 7));
        dw[168] |= uint32_t(detail::u(Entry[5][4][2], 8, 11));
        dw[168] |= uint32_t(detail::u(Entry[5][4][3], 12, 15));
        dw[168] |= uint32_t(detail::u(Entry[5][4][4], 16, 19));
        dw[168] |= uint32_t(detail::u(Entry[5][4][5], 20, 23));
        dw[168] |= uint32_t(detail::u(Entry[5][4][6], 24, 27));
        dw[168] |= uint32_t(detail::u(Entry[5][4][7], 28, 31));
        dw[169] |= uint32_t(detail::u(Entry[5][4][8], 0, 3));
        dw[169] |= uint32_t(detail::u(Entry[5][4][9], 4, 7));
        dw[169] |= uint32_t(detail::u(Entry[5][4][10], 8, 11));
        dw[169] |= uint32_t(detail::u(Entry[5][4][11], 12, 15));
        dw[169] |= uint32_t(detail::u(Entry[5][4][12], 16, 19));
        dw[169] |= uint32_t(detail::u(Entry[5][4][13], 20, 23));
        dw[169] |= uint32_t(detail::u(Entry[5][4][14], 24, 27));
        dw[169] |= uint32_t(detail::u(Entry[5][4][15], 28, 31));
        dw[170] |= uint32_t(detail::u(Entry[5][5][0], 0, 3));
        dw[170] |= uint32_t(detail::u(Entry[5][5][1], 4, 7));
        dw[170] |= uint32_t(detail::u(Entry[5][5][2], 8, 11));
        dw[170] |= uint32_t(detail::u(Entry[5][5][3], 12, 15));
        dw[170] |= uint32_t(detail::u(Entry[5][5][4], 16, 19));
        dw[170] |= uint32_t(detail::u(Entry[5][5][5], 20, 23));
        dw[170] |= uint32_t(detail::u(Entry[5][5][6], 24, 27));
        dw[170] |= uint32_t(detail::u(Entry[5][5][7], 28, 31));
        dw[171] |= uint32_t(detail::u(Entry[5][5][8], 0, 3));
        dw[171] |= uint32_t(detail::u(Entry[5][5][9], 4, 7));
        dw[171] |= uint32_t(detail::u(Entry[5][5][10], 8, 11));
        dw[171] |= uint32_t(detail::u(Entry[5][5][11], 12, 15));
        dw[171] |= uint32_t(detail::u(Entry[5][5][12], 16, 19));
        dw[171] |= uint32_t(detail::u(Entry[5][5][13], 20, 23));
        dw[171] |= uint32_t(detail::u(Entry[5][5][14], 24, 27));
        dw[171] |= uint32_t(detail::u(Entry[5][5][15], 28, 31));
        dw[172] |= uint32_t(detail::u(Entry[5][6][0], 0, 3));
        dw[172] |= uint32_t(detail::u(Entry[5][6][1], 4, 7));
        dw[172] |= uint32_t(detail::u(Entry[5][6][2], 8, 11));
        dw[172] |= uint32_t(detail::u(Entry[5][6][3], 12, 15));
        dw[172] |= uint32_t(detail::u(Entry[5][6][4], 16, 19));
        dw[172] |= uint32_t(detail::u(Entry[5][6][5], 20, 23));
        dw[172] |= uint32_t(detail::u(Entry[5][6][6], 24, 27));
        dw[172] |= uint32_t(detail::u(Entry[5][6][7], 28, 31));
        dw[173] |= uint32_t(detail::u(Entry[5][6][8], 0, 3));
        dw[173] |= uint32_t(detail::u(Entry[5][6][9], 4, 7));
        dw[173] |= uint32_t(detail::u(Entry[5][6][10], 8, 11));
        dw[173] |= uint32_t(detail::u(Entry[5][6][11], 12, 15));
        dw[173] |= uint32_t(detail::u(Entry[5][6][12], 16, 19));
        dw[173] |= uint32_t(detail::u(Entry[5][6][13], 20, 23));
        dw[173] |= uint32_t(detail::u(Entry[5][6][14], 24, 27));
        dw[173] |= uint32_t(detail::u(Entry[5][6][15], 28, 31));
        dw[174] |= uint32_t(detail::u(Entry[5][7][0], 0, 3));
        dw[174] |= uint32_t(detail::u(Entry[5][7][1], 4, 7));
        dw[174] |= uint32_t(detail::u(Entry[5][7][2], 8, 11));
        dw[174] |= uint32_t(detail::u(Entry[5][7][3], 12, 15));
        dw[174] |= uint32_t(detail::u(Entry[5][7][4], 16, 19));
        dw[174] |= uint32_t(detail::u(Entry[5][7][5], 20, 23));
        dw[174] |= uint32_t(detail::u(Entry[5][7][6], 24, 27));
        dw[174] |= uint32_t(detail::u(Entry[5][7][7], 28, 31));
        dw[175] |= uint32_t(detail::u(Entry[5][7][8], 0, 3));
        dw[175] |= uint32_t(detail::u(Entry[5][7][9], 4, 7));
        dw[175] |= uint32_t(detail::u(Entry[5][7][10], 8, 11));
        dw[175] |= uint32_t(detail::u(Entry[5][7][11], 12, 15));
        dw[175] |= uint32_t(detail::u(Entry[5][7][12], 16, 19));
        dw[175] |= uint32_t(detail::u(Entry[5][7][13], 20, 23));
        dw[175] |= uint32_t(detail::u(Entry[5][7][14], 24, 27));
        dw[175] |= uint32_t(detail::u(Entry[5][7][15], 28, 31));
        dw[176] |= uint32_t(detail::u(Entry[5][8][0], 0, 3));
        dw[176] |= uint32_t(detail::u(Entry[5][8][1], 4, 7));
        dw[176] |= uint32_t(detail::u(Entry[5][8][2], 8, 11));
        dw[176] |= uint32_t(detail::u(Entry[5][8][3], 12, 15));
        dw[176] |= uint32_t(detail::u(Entry[5][8][4], 16, 19));
        dw[176] |= uint32_t(detail::u(Entry[5][8][5], 20, 23));
        dw[176] |= uint32_t(detail::u(Entry[5][8][6], 24, 27));
        dw[176] |= uint32_t(detail::u(Entry[5][8][7], 28, 31));
        dw[177] |= uint32_t(detail::u(Entry[5][8][8], 0, 3));
        dw[177] |= uint32_t(detail::u(Entry[5][8][9], 4, 7));
        dw[177] |= uint32_t(detail::u(Entry[5][8][10], 8, 11));
        dw[177] |= uint32_t(detail::u(Entry[5][8][11], 12, 15));
        dw[177] |= uint32_t(detail::u(Entry[5][8][12], 16, 19));
        dw[177] |= uint32_t(detail::u(Entry[5][8][13], 20, 23));
        dw[177] |= uint32_t(detail::u(Entry[5][8][14], 24, 27));
        dw[177] |= uint32_t(detail::u(Entry[5][8][15], 28, 31));
        dw[178] |= uint32_t(detail::u(Entry[5][9][0], 0, 3));
        dw[178] |= uint32_t(detail::u(Entry[5][9][1], 4, 7));
        dw[178] |= uint32_t(detail::u(Entry[5][9][2], 8, 11));
        dw[178] |= uint32_t(detail::u(Entry[5][9][3], 12, 15));
        dw[178] |= uint32_t(detail::u(Entry[5][9][4], 16, 19));
        dw[178] |= uint32_t(detail::u(Entry[5][9][5], 20, 23));
        dw[178] |= uint32_t(detail::u(Entry[5][9][6], 24, 27));
        dw[178] |= uint32_t(detail::u(Entry[5][9][7], 28, 31));
        dw[179] |= uint32_t(detail::u(Entry[5][9][8], 0, 3));
        dw[179] |= uint32_t(detail::u(Entry[5][9][9], 4, 7));
        dw[179] |= uint32_t(detail::u(Entry[5][9][10], 8, 11));
        dw[179] |= uint32_t(detail::u(Entry[5][9][11], 12, 15));
        dw[179] |= uint32_t(detail::u(Entry[5][9][12], 16, 19));
        dw[179] |= uint32_t(detail::u(Entry[5][9][13], 20, 23));
        dw[179] |= uint32_t(detail::u(Entry[5][9][14], 24, 27));
        dw[179] |= uint32_t(detail::u(Entry[5][9][15], 28, 31));
        dw[180] |= uint32_t(detail::u(Entry[5][10][0], 0, 3));
        dw[180] |= uint32_t(detail::u(Entry[5][10][1], 4, 7));
        dw[180] |= uint32_t(detail::u(Entry[5][10][2], 8, 11));
        dw[180] |= uint32_t(detail::u(Entry[5][10][3], 12, 15));
        dw[180] |= uint32_t(detail::u(Entry[5][10][4], 16, 19));
        dw[180] |= uint32_t(detail::u(Entry[5][10][5], 20, 23));
        dw[180] |= uint32_t(detail::u(Entry[5][10][6], 24, 27));
        dw[180] |= uint32_t(detail::u(Entry[5][10][7], 28, 31));
        dw[181] |= uint32_t(detail::u(Entry[5][10][8], 0, 3));
        dw[181] |= uint32_t(detail::u(Entry[5][10][9], 4, 7));
        dw[181] |= uint32_t(detail::u(Entry[5][10][10], 8, 11));
        dw[181] |= uint32_t(detail::u(Entry[5][10][11], 12, 15));
        dw[181] |= uint32_t(detail::u(Entry[5][10][12], 16, 19));
        dw[181] |= uint32_t(detail::u(Entry[5][10][13], 20, 23));
        dw[181] |= uint32_t(detail::u(Entry[5][10][14], 24, 27));
        dw[181] |= uint32_t(detail::u(Entry[5][10][15], 28, 31));
        dw[182] |= uint32_t(detail::u(Entry[5][11][0], 0, 3));
        dw[182] |= uint32_t(detail::u(Entry[5][11][1], 4, 7));
        dw[182] |= uint32_t(detail::u(Entry[5][11][2], 8, 11));
        dw[182] |= uint32_t(detail::u(Entry[5][11][3], 12, 15));
        dw[182] |= uint32_t(detail::u(Entry[5][11][4], 16, 19));
        dw[182] |= uint32_t(detail::u(Entry[5][11][5], 20, 23));
        dw[182] |= uint32_t(detail::u(Entry[5][11][6], 24, 27));
        dw[182] |= uint32_t(detail::u(Entry[5][11][7], 28, 31));
        dw[183] |= uint32_t(detail::u(Entry[5][11][8], 0, 3));
        dw[183] |= uint32_t(detail::u(Entry[5][11][9], 4, 7));
        dw[183] |= uint32_t(detail::u(Entry[5][11][10], 8, 11));
        dw[183] |= uint32_t(detail::u(Entry[5][11][11], 12, 15));
        dw[183] |= uint32_t(detail::u(Entry[5][11][12], 16, 19));
        dw[183] |= uint32_t(detail::u(Entry[5][11][13], 20, 23));
        dw[183] |= uint32_t(detail::u(Entry[5][11][14], 24, 27));
        dw[183] |= uint32_t(detail::u(Entry[5][11][15], 28, 31));
        dw[184] |= uint32_t(detail::u(Entry[5][12][0], 0, 3));
        dw[184] |= uint32_t(detail::u(Entry[5][12][1], 4, 7));
        dw[184] |= uint32_t(detail::u(Entry[5][12][2], 8, 11));
        dw[184] |= uint32_t(detail::u(Entry[5][12][3], 12, 15));
        dw[184] |= uint32_t(detail::u(Entry[5][12][4], 16, 19));
        dw[184] |= uint32_t(detail::u(Entry[5][12][5], 20, 23));
        dw[184] |= uint32_t(detail::u(Entry[5][12][6], 24, 27));
        dw[184] |= uint32_t(detail::u(Entry[5][12][7], 28, 31));
        dw[185] |= uint32_t(detail::u(Entry[5][12][8], 0, 3));
        dw[185] |= uint32_t(detail::u(Entry[5][12][9], 4, 7));
        dw[185] |= uint32_t(detail::u(Entry[5][12][10], 8, 11));
        dw[185] |= uint32_t(detail::u(Entry[5][12][11], 12, 15));
        dw[185] |= uint32_t(detail::u(Entry[5][12][12], 16, 19));
        dw[185] |= uint32_t(detail::u(Entry[5][12][13], 20, 23));
        dw[185] |= uint32_t(detail::u(Entry[5][12][14], 24, 27));
        dw[185] |= uint32_t(detail::u(Entry[5][12][15], 28, 31));
        dw[186] |= uint32_t(detail::u(Entry[5][13][0], 0, 3));
        dw[186] |= uint32_t(detail::u(Entry[5][13][1], 4, 7));
        dw[186] |= uint32_t(detail::u(Entry[5][13][2], 8, 11));
        dw[186] |= uint32_t(detail::u(Entry[5][13][3], 12, 15));
        dw[186] |= uint32_t(detail::u(Entry[5][13][4], 16, 19));
        dw[186] |= uint32_t(detail::u(Entry[5][13][5], 20, 23));
        dw[186] |= uint32_t(detail::u(Entry[5][13][6], 24, 27));
        dw[186] |= uint32_t(detail::u(Entry[5][13][7], 28, 31));
        dw[187] |= uint32_t(detail::u(Entry[5][13][8], 0, 3));
        dw[187] |= uint32_t(detail::u(Entry[5][13][9], 4, 7));
        dw[187] |= uint32_t(detail::u(Entry[5][13][10], 8, 11));
        dw[187] |= uint32_t(detail::u(Entry[5][13][11], 12, 15));
        dw[187] |= uint32_t(detail::u(Entry[5][13][12], 16, 19));
        dw[187] |= uint32_t(detail::u(Entry[5][13][13], 20, 23));
        dw[187] |= uint32_t(detail::u(Entry[5][13][14], 24, 27));
        dw[187] |= uint32_t(detail::u(Entry[5][13][15], 28, 31));
        dw[188] |= uint32_t(detail::u(Entry[5][14][0], 0, 3));
        dw[188] |= uint32_t(detail::u(Entry[5][14][1], 4, 7));
        dw[188] |= uint32_t(detail::u(Entry[5][14][2], 8, 11));
        dw[188] |= uint32_t(detail::u(Entry[5][14][3], 12, 15));
        dw[188] |= uint32_t(detail::u(Entry[5][14][4], 16, 19));
        dw[188] |= uint32_t(detail::u(Entry[5][14][5], 20, 23));
        dw[188] |= uint32_t(detail::u(Entry[5][14][6], 24, 27));
        dw[188] |= uint32_t(detail::u(Entry[5][14][7], 28, 31));
        dw[189] |= uint32_t(detail::u(Entry[5][14][8], 0, 3));
        dw[189] |= uint32_t(detail::u(Entry[5][14][9], 4, 7));
        dw[189] |= uint32_t(detail::u(Entry[5][14][10], 8, 11));
        dw[189] |= uint32_t(detail::u(Entry[5][14][11], 12, 15));
        dw[189] |= uint32_t(detail::u(Entry[5][14][12], 16, 19));
        dw[189] |= uint32_t(detail::u(Entry[5][14][13], 20, 23));
        dw[189] |= uint32_t(detail::u(Entry[5][14][14], 24, 27));
        dw[189] |= uint32_t(detail::u(Entry[5][14][15], 28, 31));
        dw[190] |= uint32_t(detail::u(Entry[5][15][0], 0, 3));
        dw[190] |= uint32_t(detail::u(Entry[5][15][1], 4, 7));
        dw[190] |= uint32_t(detail::u(Entry[5][15][2], 8, 11));
        dw[190] |= uint32_t(detail::u(Entry[5][15][3], 12, 15));
        dw[190] |= uint32_t(detail::u(Entry[5][15][4], 16, 19));
        dw[190] |= uint32_t(detail::u(Entry[5][15][5], 20, 23));
        dw[190] |= uint32_t(detail::u(Entry[5][15][6], 24, 27));
        dw[190] |= uint32_t(detail::u(Entry[5][15][7], 28, 31));
        dw[191] |= uint32_t(detail::u(Entry[5][15][8], 0, 3));
        dw[191] |= uint32_t(detail::u(Entry[5][15][9], 4, 7));
        dw[191] |= uint32_t(detail::u(Entry[5][15][10], 8, 11));
        dw[191] |= uint32_t(detail::u(Entry[5][15][11], 12, 15));
        dw[191] |= uint32_t(detail::u(Entry[5][15][12], 16, 19));
        dw[191] |= uint32_t(detail::u(Entry[5][15][13], 20, 23));
        dw[191] |= uint32_t(detail::u(Entry[5][15][14], 24, 27));
        dw[191] |= uint32_t(detail::u(Entry[5][15][15], 28, 31));
        dw[192] |= uint32_t(detail::u(Entry[6][0][0], 0, 3));
        dw[192] |= uint32_t(detail::u(Entry[6][0][1], 4, 7));
        dw[192] |= uint32_t(detail::u(Entry[6][0][2], 8, 11));
        dw[192] |= uint32_t(detail::u(Entry[6][0][3], 12, 15));
        dw[192] |= uint32_t(detail::u(Entry[6][0][4], 16, 19));
        dw[192] |= uint32_t(detail::u(Entry[6][0][5], 20, 23));
        dw[192] |= uint32_t(detail::u(Entry[6][0][6], 24, 27));
        dw[192] |= uint32_t(detail::u(Entry[6][0][7], 28, 31));
        dw[193] |= uint32_t(detail::u(Entry[6][0][8], 0, 3));
        dw[193] |= uint32_t(detail::u(Entry[6][0][9], 4, 7));
        dw[193] |= uint32_t(detail::u(Entry[6][0][10], 8, 11));
        dw[193] |= uint32_t(detail::u(Entry[6][0][11], 12, 15));
        dw[193] |= uint32_t(detail::u(Entry[6][0][12], 16, 19));
        dw[193] |= uint32_t(detail::u(Entry[6][0][13], 20, 23));
        dw[193] |= uint32_t(detail::u(Entry[6][0][14], 24, 27));
        dw[193] |= uint32_t(detail::u(Entry[6][0][15], 28, 31));
        dw[194] |= uint32_t(detail::u(Entry[6][1][0], 0, 3));
        dw[194] |= uint32_t(detail::u(Entry[6][1][1], 4, 7));
        dw[194] |= uint32_t(detail::u(Entry[6][1][2], 8, 11));
        dw[194] |= uint32_t(detail::u(Entry[6][1][3], 12, 15));
        dw[194] |= uint32_t(detail::u(Entry[6][1][4], 16, 19));
        dw[194] |= uint32_t(detail::u(Entry[6][1][5], 20, 23));
        dw[194] |= uint32_t(detail::u(Entry[6][1][6], 24, 27));
        dw[194] |= uint32_t(detail::u(Entry[6][1][7], 28, 31));
        dw[195] |= uint32_t(detail::u(Entry[6][1][8], 0, 3));
        dw[195] |= uint32_t(detail::u(Entry[6][1][9], 4, 7));
        dw[195] |= uint32_t(detail::u(Entry[6][1][10], 8, 11));
        dw[195] |= uint32_t(detail::u(Entry[6][1][11], 12, 15));
        dw[195] |= uint32_t(detail::u(Entry[6][1][12], 16, 19));
        dw[195] |= uint32_t(detail::u(Entry[6][1][13], 20, 23));
        dw[195] |= uint32_t(detail::u(Entry[6][1][14], 24, 27));
        dw[195] |= uint32_t(detail::u(Entry[6][1][15], 28, 31));
        dw[196] |= uint32_t(detail::u(Entry[6][2][0], 0, 3));
        dw[196] |= uint32_t(detail::u(Entry[6][2][1], 4, 7));
        dw[196] |= uint32_t(detail::u(Entry[6][2][2], 8, 11));
        dw[196] |= uint32_t(detail::u(Entry[6][2][3], 12, 15));
        dw[196] |= uint32_t(detail::u(Entry[6][2][4], 16, 19));
        dw[196] |= uint32_t(detail::u(Entry[6][2][5], 20, 23));
        dw[196] |= uint32_t(detail::u(Entry[6][2][6], 24, 27));
        dw[196] |= uint32_t(detail::u(Entry[6][2][7], 28, 31));
        dw[197] |= uint32_t(detail::u(Entry[6][2][8], 0, 3));
        dw[197] |= uint32_t(detail::u(Entry[6][2][9], 4, 7));
        dw[197] |= uint32_t(detail::u(Entry[6][2][10], 8, 11));
        dw[197] |= uint32_t(detail::u(Entry[6][2][11], 12, 15));
        dw[197] |= uint32_t(detail::u(Entry[6][2][12], 16, 19));
        dw[197] |= uint32_t(detail::u(Entry[6][2][13], 20, 23));
        dw[197] |= uint32_t(detail::u(Entry[6][2][14], 24, 27));
        dw[197] |= uint32_t(detail::u(Entry[6][2][15], 28, 31));
        dw[198] |= uint32_t(detail::u(Entry[6][3][0], 0, 3));
        dw[198] |= uint32_t(detail::u(Entry[6][3][1], 4, 7));
        dw[198] |= uint32_t(detail::u(Entry[6][3][2], 8, 11));
        dw[198] |= uint32_t(detail::u(Entry[6][3][3], 12, 15));
        dw[198] |= uint32_t(detail::u(Entry[6][3][4], 16, 19));
        dw[198] |= uint32_t(detail::u(Entry[6][3][5], 20, 23));
        dw[198] |= uint32_t(detail::u(Entry[6][3][6], 24, 27));
        dw[198] |= uint32_t(detail::u(Entry[6][3][7], 28, 31));
        dw[199] |= uint32_t(detail::u(Entry[6][3][8], 0, 3));
        dw[199] |= uint32_t(detail::u(Entry[6][3][9], 4, 7));
        dw[199] |= uint32_t(detail::u(Entry[6][3][10], 8, 11));
        dw[199] |= uint32_t(detail::u(Entry[6][3][11], 12, 15));
        dw[199] |= uint32_t(detail::u(Entry[6][3][12], 16, 19));
        dw[199] |= uint32_t(detail::u(Entry[6][3][13], 20, 23));
        dw[199] |= uint32_t(detail::u(Entry[6][3][14], 24, 27));
        dw[199] |= uint32_t(detail::u(Entry[6][3][15], 28, 31));
        dw[200] |= uint32_t(detail::u(Entry[6][4][0], 0, 3));
        dw[200] |= uint32_t(detail::u(Entry[6][4][1], 4, 7));
        dw[200] |= uint32_t(detail::u(Entry[6][4][2], 8, 11));
        dw[200] |= uint32_t(detail::u(Entry[6][4][3], 12, 15));
        dw[200] |= uint32_t(detail::u(Entry[6][4][4], 16, 19));
        dw[200] |= uint32_t(detail::u(Entry[6][4][5], 20, 23));
        dw[200] |= uint32_t(detail::u(Entry[6][4][6], 24, 27));
        dw[200] |= uint32_t(detail::u(Entry[6][4][7], 28, 31));
        dw[201] |= uint32_t(detail::u(Entry[6][4][8], 0, 3));
        dw[201] |= uint32_t(detail::u(Entry[6][4][9], 4, 7));
        dw[201] |= uint32_t(detail::u(Entry[6][4][10], 8, 11));
        dw[201] |= uint32_t(detail::u(Entry[6][4][11], 12, 15));
        dw[201] |= uint32_t(detail::u(Entry[6][4][12], 16, 19));
        dw[201] |= uint32_t(detail::u(Entry[6][4][13], 20, 23));
        dw[201] |= uint32_t(detail::u(Entry[6][4][14], 24, 27));
        dw[201] |= uint32_t(detail::u(Entry[6][4][15], 28, 31));
        dw[202] |= uint32_t(detail::u(Entry[6][5][0], 0, 3));
        dw[202] |= uint32_t(detail::u(Entry[6][5][1], 4, 7));
        dw[202] |= uint32_t(detail::u(Entry[6][5][2], 8, 11));
        dw[202] |= uint32_t(detail::u(Entry[6][5][3], 12, 15));
        dw[202] |= uint32_t(detail::u(Entry[6][5][4], 16, 19));
        dw[202] |= uint32_t(detail::u(Entry[6][5][5], 20, 23));
        dw[202] |= uint32_t(detail::u(Entry[6][5][6], 24, 27));
        dw[202] |= uint32_t(detail::u(Entry[6][5][7], 28, 31));
        dw[203] |= uint32_t(detail::u(Entry[6][5][8], 0, 3));
        dw[203] |= uint32_t(detail::u(Entry[6][5][9], 4, 7));
        dw[203] |= uint32_t(detail::u(Entry[6][5][10], 8, 11));
        dw[203] |= uint32_t(detail::u(Entry[6][5][11], 12, 15));
        dw[203] |= uint32_t(detail::u(Entry[6][5][12], 16, 19));
        dw[203] |= uint32_t(detail::u(Entry[6][5][13], 20, 23));
        dw[203] |= uint32_t(detail::u(Entry[6][5][14], 24, 27));
        dw[203] |= uint32_t(detail::u(Entry[6][5][15], 28, 31));
        dw[204] |= uint32_t(detail::u(Entry[6][6][0], 0, 3));
        dw[204] |= uint32_t(detail::u(Entry[6][6][1], 4, 7));
        dw[204] |= uint32_t(detail::u(Entry[6][6][2], 8, 11));
        dw[204] |= uint32_t(detail::u(Entry[6][6][3], 12, 15));
        dw[204] |= uint32_t(detail::u(Entry[6][6][4], 16, 19));
        dw[204] |= uint32_t(detail::u(Entry[6][6][5], 20, 23));
        dw[204] |= uint32_t(detail::u(Entry[6][6][6], 24, 27));
        dw[204] |= uint32_t(detail::u(Entry[6][6][7], 28, 31));
        dw[205] |= uint32_t(detail::u(Entry[6][6][8], 0, 3));
        dw[205] |= uint32_t(detail::u(Entry[6][6][9], 4, 7));
        dw[205] |= uint32_t(detail::u(Entry[6][6][10], 8, 11));
        dw[205] |= uint32_t(detail::u(Entry[6][6][11], 12, 15));
        dw[205] |= uint32_t(detail::u(Entry[6][6][12], 16, 19));
        dw[205] |= uint32_t(detail::u(Entry[6][6][13], 20, 23));
        dw[205] |= uint32_t(detail::u(Entry[6][6][14], 24, 27));
        dw[205] |= uint32_t(detail::u(Entry[6][6][15], 28, 31));
        dw[206] |= uint32_t(detail::u(Entry[6][7][0], 0, 3));
        dw[206] |= uint32_t(detail::u(Entry[6][7][1], 4, 7));
        dw[206] |= uint32_t(detail::u(Entry[6][7][2], 8, 11));
        dw[206] |= uint32_t(detail::u(Entry[6][7][3], 12, 15));
        dw[206] |= uint32_t(detail::u(Entry[6][7][4], 16, 19));
        dw[206] |= uint32_t(detail::u(Entry[6][7][5], 20, 23));
        dw[206] |= uint32_t(detail::u(Entry[6][7][6], 24, 27));
        dw[206] |= uint32_t(detail::u(Entry[6][7][7], 28, 31));
        dw[207] |= uint32_t(detail::u(Entry[6][7][8], 0, 3));
        dw[207] |= uint32_t(detail::u(Entry[6][7][9], 4, 7));
        dw[207] |= uint32_t(detail::u(Entry[6][7][10], 8, 11));
        dw[207] |= uint32_t(detail::u(Entry[6][7][11], 12, 15));
        dw[207] |= uint32_t(detail::u(Entry[6][7][12], 16, 19));
        dw[207] |= uint32_t(detail::u(Entry[6][7][13], 20, 23));
        dw[207] |= uint32_t(detail::u(Entry[6][7][14], 24, 27));
        dw[207] |= uint32_t(detail::u(Entry[6][7][15], 28, 31));
        dw[208] |= uint32_t(detail::u(Entry[6][8][0], 0, 3));
        dw[208] |= uint32_t(detail::u(Entry[6][8][1], 4, 7));
        dw[208] |= uint32_t(detail::u(Entry[6][8][2], 8, 11));
        dw[208] |= uint32_t(detail::u(Entry[6][8][3], 12, 15));
        dw[208] |= uint32_t(detail::u(Entry[6][8][4], 16, 19));
        dw[208] |= uint32_t(detail::u(Entry[6][8][5], 20, 23));
        dw[208] |= uint32_t(detail::u(Entry[6][8][6], 24, 27));
        dw[208] |= uint32_t(detail::u(Entry[6][8][7], 28, 31));
        dw[209] |= uint32_t(detail::u(Entry[6][8][8], 0, 3));
        dw[209] |= uint32_t(detail::u(Entry[6][8][9], 4, 7));
        dw[209] |= uint32_t(detail::u(Entry[6][8][10], 8, 11));
        dw[209] |= uint32_t(detail::u(Entry[6][8][11], 12, 15));
        dw[209] |= uint32_t(detail::u(Entry[6][8][12], 16, 19));
        dw[209] |= uint32_t(detail::u(Entry[6][8][13], 20, 23));
        dw[209] |= uint32_t(detail::u(Entry[6][8][14], 24, 27));
        dw[209] |= uint32_t(detail::u(Entry[6][8][15], 28, 31));
        dw[210] |= uint32_t(detail::u(Entry[6][9][0], 0, 3));
        dw[210] |= uint32_t(detail::u(Entry[6][9][1], 4, 7));
        dw[210] |= uint32_t(detail::u(Entry[6][9][2], 8, 11));
        dw[210] |= uint32_t(detail::u(Entry[6][9][3], 12, 15));
        dw[210] |= uint32_t(detail::u(Entry[6][9][4], 16, 19));
        dw[210] |= uint32_t(detail::u(Entry[6][9][5], 20, 23));
        dw[210] |= uint32_t(detail::u(Entry[6][9][6], 24, 27));
        dw[210] |= uint32_t(detail::u(Entry[6][9][7], 28, 31));
        dw[211] |= uint32_t(detail::u(Entry[6][9][8], 0, 3));
        dw[211] |= uint32_t(detail::u(Entry[6][9][9], 4, 7));
        dw[211] |= uint32_t(detail::u(Entry[6][9][10], 8, 11));
        dw[211] |= uint32_t(detail::u(Entry[6][9][11], 12, 15));
        dw[211] |= uint32_t(detail::u(Entry[6][9][12], 16, 19));
        dw[211] |= uint32_t(detail::u(Entry[6][9][13], 20, 23));
        dw[211] |= uint32_t(detail::u(Entry[6][9][14], 24, 27));
        dw[211] |= uint32_t(detail::u(Entry[6][9][15], 28, 31));
        dw[212] |= uint32_t(detail::u(Entry[6][10][0], 0, 3));
        dw[212] |= uint32_t(detail::u(Entry[6][10][1], 4, 7));
        dw[212] |= uint32_t(detail::u(Entry[6][10][2], 8, 11));
        dw[212] |= uint32_t(detail::u(Entry[6][10][3], 12, 15));
        dw[212] |= uint32_t(detail::u(Entry[6][10][4], 16, 19));
        dw[212] |= uint32_t(detail::u(Entry[6][10][5], 20, 23));
        dw[212] |= uint32_t(detail::u(Entry[6][10][6], 24, 27));
        dw[212] |= uint32_t(detail::u(Entry[6][10][7], 28, 31));
        dw[213] |= uint32_t(detail::u(Entry[6][10][8], 0, 3));
        dw[213] |= uint32_t(detail::u(Entry[6][10][9], 4, 7));
        dw[213] |= uint32_t(detail::u(Entry[6][10][10], 8, 11));
        dw[213] |= uint32_t(detail::u(Entry[6][10][11], 12, 15));
        dw[213] |= uint32_t(detail::u(Entry[6][10][12], 16, 19));
        dw[213] |= uint32_t(detail::u(Entry[6][10][13], 20, 23));
        dw[213] |= uint32_t(detail::u(Entry[6][10][14], 24, 27));
        dw[213] |= uint32_t(detail::u(Entry[6][10][15], 28, 31));
        dw[214] |= uint32_t(detail::u(Entry[6][11][0], 0, 3));
        dw[214] |= uint32_t(detail::u(Entry[6][11][1], 4, 7));
        dw[214] |= uint32_t(detail::u(Entry[6][11][2], 8, 11));
        dw[214] |= uint32_t(detail::u(Entry[6][11][3], 12, 15));
        dw[214] |= uint32_t(detail::u(Entry[6][11][4], 16, 19));
        dw[214] |= uint32_t(detail::u(Entry[6][11][5], 20, 23));
        dw[214] |= uint32_t(detail::u(Entry[6][11][6], 24, 27));
        dw[214] |= uint32_t(detail::u(Entry[6][11][7], 28, 31));
        dw[215] |= uint32_t(detail::u(Entry[6][11][8], 0, 3));
        dw[215] |= uint32_t(detail::u(Entry[6][11][9], 4, 7));
        dw[215] |= uint32_t(detail::u(Entry[6][11][10], 8, 11));
        dw[215] |= uint32_t(detail::u(Entry[6][11][11], 12, 15));
        dw[215] |= uint32_t(detail::u(Entry[6][11][12], 16, 19));
        dw[215] |= uint32_t(detail::u(Entry[6][11][13], 20, 23));
        dw[215] |= uint32_t(detail::u(Entry[6][11][14], 24, 27));
        dw[215] |= uint32_t(detail::u(Entry[6][11][15], 28, 31));
        dw[216] |= uint32_t(detail::u(Entry[6][12][0], 0, 3));
        dw[216] |= uint32_t(detail::u(Entry[6][12][1], 4, 7));
        dw[216] |= uint32_t(detail::u(Entry[6][12][2], 8, 11));
        dw[216] |= uint32_t(detail::u(Entry[6][12][3], 12, 15));
        dw[216] |= uint32_t(detail::u(Entry[6][12][4], 16, 19));
        dw[216] |= uint32_t(detail::u(Entry[6][12][5], 20, 23));
        dw[216] |= uint32_t(detail::u(Entry[6][12][6], 24, 27));
        dw[216] |= uint32_t(detail::u(Entry[6][12][7], 28, 31));
        dw[217] |= uint32_t(detail::u(Entry[6][12][8], 0, 3));
        dw[217] |= uint32_t(detail::u(Entry[6][12][9], 4, 7));
        dw[217] |= uint32_t(detail::u(Entry[6][12][10], 8, 11));
        dw[217] |= uint32_t(detail::u(Entry[6][12][11], 12, 15));
        dw[217] |= uint32_t(detail::u(Entry[6][12][12], 16, 19));
        dw[217] |= uint32_t(detail::u(Entry[6][12][13], 20, 23));
        dw[217] |= uint32_t(detail::u(Entry[6][12][14], 24, 27));
        dw[217] |= uint32_t(detail::u(Entry[6][12][15], 28, 31));
        dw[218] |= uint32_t(detail::u(Entry[6][13][0], 0, 3));
        dw[218] |= uint32_t(detail::u(Entry[6][13][1], 4, 7));
        dw[218] |= uint32_t(detail::u(Entry[6][13][2], 8, 11));
        dw[218] |= uint32_t(detail::u(Entry[6][13][3], 12, 15));
        dw[218] |= uint32_t(detail::u(Entry[6][13][4], 16, 19));
        dw[218] |= uint32_t(detail::u(Entry[6][13][5], 20, 23));
        dw[218] |= uint32_t(detail::u(Entry[6][13][6], 24, 27));
        dw[218] |= uint32_t(detail::u(Entry[6][13][7], 28, 31));
        dw[219] |= uint32_t(detail::u(Entry[6][13][8], 0, 3));
        dw[219] |= uint32_t(detail::u(Entry[6][13][9], 4, 7));
        dw[219] |= uint32_t(detail::u(Entry[6][13][10], 8, 11));
        dw[219] |= uint32_t(detail::u(Entry[6][13][11], 12, 15));
        dw[219] |= uint32_t(detail::u(Entry[6][13][12], 16, 19));
        dw[219] |= uint32_t(detail::u(Entry[6][13][13], 20, 23));
        dw[219] |= uint32_t(detail::u(Entry[6][13][14], 24, 27));
        dw[219] |= uint32_t(detail::u(Entry[6][13][15], 28, 31));
        dw[220] |= uint32_t(detail::u(Entry[6][14][0], 0, 3));
        dw[220] |= uint32_t(detail::u(Entry[6][14][1], 4, 7));
        dw[220] |= uint32_t(detail::u(Entry[6][14][2], 8, 11));
        dw[220] |= uint32_t(detail::u(Entry[6][14][3], 12, 15));
        dw[220] |= uint32_t(detail::u(Entry[6][14][4], 16, 19));
        dw[220] |= uint32_t(detail::u(Entry[6][14][5], 20, 23));
        dw[220] |= uint32_t(detail::u(Entry[6][14][6], 24, 27));
        dw[220] |= uint32_t(detail::u(Entry[6][14][7], 28, 31));
        dw[221] |= uint32_t(detail::u(Entry[6][14][8], 0, 3));
        dw[221] |= uint32_t(detail::u(Entry[6][14][9], 4, 7));
        dw[221] |= uint32_t(detail::u(Entry[6][14][10], 8, 11));
        dw[221] |= uint32_t(detail::u(Entry[6][14][11], 12, 15));
        dw[221] |= uint32_t(detail::u(Entry[6][14][12], 16, 19));
        dw[221] |= uint32_t(detail::u(Entry[6][14][13], 20, 23));
        dw[221] |= uint32_t(detail::u(Entry[6][14][14], 24, 27));
        dw[221] |= uint32_t(detail::u(Entry[6][14][15], 28, 31));
        dw[222] |= uint32_t(detail::u(Entry[6][15][0], 0, 3));
        dw[222] |= uint32_t(detail::u(Entry[6][15][1], 4, 7));
        dw[222] |= uint32_t(detail::u(Entry[6][15][2], 8, 11));
        dw[222] |= uint32_t(detail::u(Entry[6][15][3], 12, 15));
        dw[222] |= uint32_t(detail::u(Entry[6][15][4], 16, 19));
        dw[222] |= uint32_t(detail::u(Entry[6][15][5], 20, 23));
        dw[222] |= uint32_t(detail::u(Entry[6][15][6], 24, 27));
        dw[222] |= uint32_t(detail::u(Entry[6][15][7], 28, 31));
        dw[223] |= uint32_t(detail::u(Entry[6][15][8], 0, 3));
        dw[223] |= uint32_t(detail::u(Entry[6][15][9], 4, 7));
        dw[223] |= uint32_t(detail::u(Entry[6][15][10], 8, 11));
        dw[223] |= uint32_t(detail::u(Entry[6][15][11], 12, 15));
        dw[223] |= uint32_t(detail::u(Entry[6][15][12], 16, 19));
        dw[223] |= uint32_t(detail::u(Entry[6][15][13], 20, 23));
        dw[223] |= uint32_t(detail::u(Entry[6][15][14], 24, 27));
        dw[223] |= uint32_t(detail::u(Entry[6][15][15], 28, 31));
    }
};

// struct CPS_STATE (gen125.xml)
struct CPS_STATE {
    static constexpr uint32_t kLength = 8;
    static constexpr uint32_t CPS_MODE_NONE = 0;
    static constexpr uint32_t CPS_MODE_CONSTANT = 1;
    static constexpr uint32_t CPS_MODE_RADIAL = 2;
    static constexpr uint32_t Xaxis = 0;
    static constexpr uint32_t Yaxis = 1;
    static constexpr uint32_t PASSTHROUGH = 0;
    static constexpr uint32_t OVERRIDE = 1;
    static constexpr uint32_t HIGH_QUALITY = 2;
    static constexpr uint32_t LOW_QUALITY = 3;
    static constexpr uint32_t RELATIVE = 4;
    float MinCPSizeX = 0.0f;
    bool StatisticsEnable = false;
    uint32_t CoarsePixelShadingMode = 0;
    uint32_t ScaleAxis = 0;
    float MinCPSizeY = 0.0f;
    uint32_t Combiner1OpcodeforCPsize = 0;
    uint32_t Combiner0OpcodeforCPsize = 0;
    float MaxCPSizeX = 0.0f;
    float MaxCPSizeY = 0.0f;
    int32_t Y_Focal = 0;
    int32_t X_Focal = 0;
    uint32_t My = 0;
    uint32_t Mx = 0;
    uint32_t Rmin = 0;
    uint32_t Aspect = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::sf(MinCPSizeX, 0, 10, 7));
        dw[0] |= uint32_t(detail::u(StatisticsEnable, 11, 11));
        dw[0] |= uint32_t(detail::u(CoarsePixelShadingMode, 12, 13));
        dw[0] |= uint32_t(detail::u(ScaleAxis, 14, 14));
        dw[0] |= uint32_t(detail::sf(MinCPSizeY, 15, 25, 7));
        dw[0] |= uint32_t(detail::u(Combiner1OpcodeforCPsize, 26, 28));
        dw[0] |= uint32_t(detail::u(Combiner0OpcodeforCPsize, 29, 31));
        dw[1] |= uint32_t(detail::sf(MaxCPSizeX, 0, 10, 7));
        dw[1] |= uint32_t(detail::sf(MaxCPSizeY, 16, 26, 7));
        dw[2] |= uint32_t(detail::i(Y_Focal, 0, 15));
        dw[3] |= uint32_t(detail::i(X_Focal, 0, 15));
        dw[4] |= uint32_t(detail::u(My, 0, 31));
        dw[5] |= uint32_t(detail::u(Mx, 0, 31));
        dw[6] |= uint32_t(detail::u(Rmin, 0, 31));
        dw[7] |= uint32_t(detail::u(Aspect, 0, 31));
    }
};

// instruction 3DSTATE_DRAWING_RECTANGLE_FAST (xe2.xml)
struct T3DSTATE_DRAWING_RECTANGLE_FAST {
    static constexpr uint32_t kLength = 4;
    static constexpr uint32_t kBias = 2;
    static constexpr uint32_t Legacy = 0;
    static constexpr uint32_t Core0Enabled = 1;
    static constexpr uint32_t Core1Enabled = 2;
    uint32_t DWordLength = 2;
    uint32_t CoreModeSelect = 0;
    uint32_t _3DCommandSubOpcode = 0;
    uint32_t _3DCommandOpcode = 0;
    uint32_t CommandSubType = 3;
    uint32_t CommandType = 3;
    uint32_t ClippedDrawingRectangleXMin = 0;
    uint32_t ClippedDrawingRectangleYMin = 0;
    uint32_t ClippedDrawingRectangleXMax = 0;
    uint32_t ClippedDrawingRectangleYMax = 0;
    int32_t DrawingRectangleOriginX = 0;
    int32_t DrawingRectangleOriginY = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(CoreModeSelect, 14, 15));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        dw[1] |= uint32_t(detail::u(ClippedDrawingRectangleXMin, 0, 15));
        dw[1] |= uint32_t(detail::u(ClippedDrawingRectangleYMin, 16, 31));
        dw[2] |= uint32_t(detail::u(ClippedDrawingRectangleXMax, 0, 15));
        dw[2] |= uint32_t(detail::u(ClippedDrawingRectangleYMax, 16, 31));
        dw[3] |= uint32_t(detail::i(DrawingRectangleOriginX, 0, 15));
        dw[3] |= uint32_t(detail::i(DrawingRectangleOriginY, 16, 31));
    }
};

// instruction STATE_SYSTEM_MEM_FENCE_ADDRESS (xe2.xml)
struct STATE_SYSTEM_MEM_FENCE_ADDRESS {
    static constexpr uint32_t kLength = 3;
    static constexpr uint32_t kBias = 2;
    uint32_t DWordLength = 1;
    bool ContextRestoreInvalid = 0;
    uint32_t _3DCommandSubOpcode = 9;
    uint32_t _3DCommandOpcode = 1;
    uint32_t CommandSubType = 0;
    uint32_t CommandType = 3;
    uint64_t SystemMemoryFenceAddress = 0;
    void pack(uint32_t* dw) const {
        for (uint32_t i = 0; i < kLength; ++i) dw[i] = 0;
        dw[0] |= uint32_t(detail::u(DWordLength, 0, 7));
        dw[0] |= uint32_t(detail::u(ContextRestoreInvalid, 15, 15));
        dw[0] |= uint32_t(detail::u(_3DCommandSubOpcode, 16, 23));
        dw[0] |= uint32_t(detail::u(_3DCommandOpcode, 24, 26));
        dw[0] |= uint32_t(detail::u(CommandSubType, 27, 28));
        dw[0] |= uint32_t(detail::u(CommandType, 29, 31));
        detail::put2(dw + 1, detail::a(SystemMemoryFenceAddress, 12, 63));
    }
};

} // namespace fb::xe::gx200
