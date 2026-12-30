// AMD RDNA wave32 compiler for the shared shader IR
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "core/shader/ir.h"

namespace fb::rdna {

enum class Isa : uint8_t { kGfx101, kGfx103, kGfx11, kGfx12, kGfx9Display };

constexpr bool is_gfx11_plus(Isa isa) { return isa == Isa::kGfx11 || isa == Isa::kGfx12; }

// Physical wave32 allocation. PGM_RSRC1 encodes VGPRS in units of 8 on GFX10.x.
constexpr uint32_t wave32_vgpr_alloc(Isa isa, uint32_t count) {
    const uint32_t granule = isa == Isa::kGfx101 ? 8 : 16;
    return (count + granule - 1) & ~(granule - 1);
}

// Raw byte addressing, XYZW, BUF_FMT_32_UINT, OOB_SELECT_RAW, and on GFX10.x
// RESOURCE_LEVEL, a reserved bit on GFX11/GFX12. A zero descriptor denotes an unbound resource.
constexpr uint32_t raw_buffer_control(Isa isa) {
    return 0xfacu | (20u << 12) | (is_gfx11_plus(isa) ? 0 : 1u << 24) | (3u << 28);
}

struct ComputeShader {
    gpu::Vec<uint32_t> code;
    uint32_t num_vgprs = 0, lds_bytes = 0;
};

// Structured buffer view for a compute storage image. Strides are in texels.
struct TypedImage {
    uint32_t w, h, d, row, slice, slot;
};

// Wave32, USER_SGPR = 8: s[0:1] storage and s[2:3] constant buffer descriptor tables,
// s[4:6] group counts, s7 reserved. Raw buffers use STRIDE = 0, OOB_SELECT = 3,
// NUM_RECORDS = byte size rounded down to complete dwords. Optional images are
// indexed by image unit and use a structured V# at the assigned storage slot.
// Enable all TGID inputs (s8..10) and TIDIG_COMP_CNT = 2 (v0..2, packed in v0 on GFX11).
// Unsupported modules and allocation failures return false with an empty output.
bool compile_compute(Isa isa, const gpu::shader::Module& ir, ComputeShader& out, const TypedImage* images = nullptr);

namespace isa { struct Encoder; }

// Pixel shader stage interface of the graphics backend. The shared compiler
// lowers arithmetic, constants, flow control, discard and derivatives.
struct FragmentIo {
    bool single_level = false;
    bool direct_2d(Isa target, const gpu::shader::Inst& i) const {
        namespace S = gpu::shader;
        return single_level && target == Isa::kGfx103 && i.op == S::Op::kTex &&
               i.target == S::TexTarget::k2D && !S::has_tex_offset(i);
    }
    // VGPRs per texture/interp op: three gathered vec4 operands, then free scratch/address space.
    static constexpr uint32_t kTexRegs = 12 + 16;
    static constexpr uint32_t kBaryRegs = 9; // four barycentric pairs and pull-model 1/W
    // Write input i to VGPRs [first + 4i, first + 4i + 4) from the hardware inputs.
    // When bary is non-zero, save barycentric pairs in [bary, bary + kBaryRegs).
    virtual bool inputs(isa::Encoder& enc, const gpu::shader::Module& ir, uint32_t first, uint32_t bary) = 0;
    // Operand k of i is in [ops + 4k, ops + 4k + 4), followed by free VGPRs.
    // The result vec4 goes to [dst, dst + 4).
    virtual bool texture(isa::Encoder& enc, const gpu::shader::Inst& i, uint32_t ops, uint32_t dst) = 0;
    virtual bool interp(isa::Encoder& enc, const gpu::shader::Inst& i, uint32_t ops, uint32_t dst) = 0;
    // EXEC is the pixel valid mask. Output o is in [first + 4o, first + 4o + 4).
    virtual bool exports(isa::Encoder& enc, const gpu::shader::Module& ir, uint32_t first) = 0;
};

// The hardware SGPR inputs start with the backend's user data. The first
// free SGPR after them holds the live pixel mask.
struct FragmentShader {
    gpu::Vec<uint32_t> code;
    uint32_t num_vgprs = 0;
    bool kills = false, derivatives = false;
    bool needs_mip_table = true; // false when all texture operations use direct descriptors
    const char* why = nullptr; // the refused construct after a failure
};
bool compile_fragment(Isa isa, const gpu::shader::Module& ir, FragmentIo& io, uint32_t live_sgpr, FragmentShader& out);

// Emit a texture sample/load/resinfo instruction for any stage.
// sbase is the even SGPR pair holding the T#/S# table (64 bytes per unit).
bool emit_image_op(isa::Encoder& enc, const gpu::shader::Inst& i, uint32_t ops, uint32_t dst,
                   uint32_t sbase, bool is_fs, const char*& why, bool direct_2d = false, uint32_t gather = 0);

} // namespace fb::rdna
