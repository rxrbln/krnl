// Arm Mali Valhall (v10) shader compiler: lowers gpu::shader::Module (VS/FS/CS) to 64-bit Valhall ISA
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/mali-valhall/valhall_shader.h"
#include "drivers/mali-valhall/valhall_isa.h"

namespace fb::valhall {

namespace {

namespace sh = gpu::shader;

// Register file layout (64 32-bit registers per thread):
//   r0..r47 : allocated vec4 slots for IR inputs, outputs, and temps (12 vec4s = 48 scalar regs)
//   r48..r51: 4-component staging / temporary scratch vec4
//   r52..r53: 64-bit address pair scratch
//   r54     : scalar scratch
//   r55..r63: Valhall hardware preloaded system registers
constexpr uint32_t kMaxAllocRegs = 48u;
constexpr uint32_t kScratchVec   = 48u; // r48..r51
constexpr uint32_t kScratchAddr  = 52u; // r52:r53
constexpr uint32_t kScratchTmp   = 54u; // r54

// Hardware preload masks (SPD word 1: bit k = R(48 + k))
constexpr uint16_t kPreloadR57 = 1u << (57u - 48u);
constexpr uint16_t kPreloadR58 = 1u << (58u - 48u);
constexpr uint16_t kPreloadR59 = 1u << (59u - 48u);
constexpr uint16_t kPreloadR60 = 1u << (60u - 48u);
constexpr uint16_t kPreloadR61 = 1u << (61u - 48u);

struct Compiler {
    const sh::Module& mod;
    CompiledShader& out;

    // Base scalar register for each IR input, output, and temp vec4 (each occupies 4 consecutive regs).
    uint32_t in_base[sh::kMaxIo]{};
    uint32_t out_base[sh::kMaxIo]{};
    uint32_t temp_base[16]{};
    uint32_t next_reg = 0;

    // Control-flow patch stack
    struct CfEntry {
        bool is_loop = false;
        uint32_t start_pc = 0;     // Loop header PC
        uint32_t branch_pc = 0;    // If/Else branch PC to patch
        uint32_t breaks[8]{};
        uint32_t nbreaks = 0;
    };
    CfEntry cf[16]{};
    uint32_t cf_depth = 0;

    uint32_t pc() const { return uint32_t(out.words.size()); }

    bool emit(uint64_t w) {
        return out.words.push(w);
    }

    bool fail(const char* msg) {
        out.error = msg;
        return false;
    }

    bool alloc_vec4(uint32_t& base) {
        if (next_reg + 4u > kMaxAllocRegs) return fail("register limit exceeded");
        base = next_reg;
        next_reg += 4u;
        if (next_reg - 1u > out.max_reg) out.max_reg = next_reg - 1u;
        return true;
    }

    void patch_branch(uint32_t at_pc, uint32_t target_pc) {
        const int32_t rel = int32_t(target_pc) - int32_t(at_pc) - 1;
        uint64_t w = out.words[at_pc];
        w &= ~(0x7FFFFFFull << 8);
        w |= (uint64_t(uint32_t(rel)) & 0x7FFFFFFull) << 8;
        out.words[at_pc] = w;
    }

    // Load a 32-bit immediate value into a destination GP register (uses inline LUT when possible).
    bool emit_load_imm32(uint32_t dst, uint32_t val) {
        const int32_t lut = isa::find_imm_lut(val);
        if (lut >= 0) return emit(isa::mov_i32(dst, isa::imm_lut(uint32_t(lut))));
        return emit(isa::iadd_imm_i32(dst, isa::kImmZero, val));
    }

    // Resolve a scalar component of an IR Src into a Valhall 8-bit source operand (may emit loads into tmp_reg).
    bool resolve_src(const sh::Src& s, uint32_t lane, uint32_t tmp_reg, uint8_t& hw_src) {
        const uint32_t comp = sh::swz_comp(s.swizzle, uint8_t(lane));
        switch (s.file) {
        case sh::File::kTemp:
            if (s.index >= 16u || s.index >= mod.temps) return fail("temp index out of range");
            hw_src = isa::reg(temp_base[s.index] + comp);
            return true;
        case sh::File::kInput:
            if (s.index >= mod.inputs.size()) return fail("input index out of range");
            hw_src = isa::reg(in_base[s.index] + comp);
            return true;
        case sh::File::kOutput:
            if (s.index >= mod.outputs.size()) return fail("output index out of range");
            hw_src = isa::reg(out_base[s.index] + comp);
            return true;
        case sh::File::kImm: {
            const uint32_t off = s.index * 4u + comp;
            if (off >= mod.imm.size()) return fail("imm index out of range");
            const uint32_t val = mod.imm[off];
            const int32_t lut = isa::find_imm_lut(val);
            if (lut >= 0) {
                hw_src = isa::imm_lut(uint32_t(lut));
                return true;
            }
            if (!emit(isa::iadd_imm_i32(tmp_reg, isa::kImmZero, val))) return false;
            hw_src = isa::reg(tmp_reg);
            return true;
        }
        case sh::File::kConst: {
            // Cbuf 0 first 16 vec4s map directly into FAU uniforms u0..u63 (32 64-bit slots).
            if (s.buf == 0u && s.index < 16u && s.rel == sh::kNoRel) {
                const uint32_t u = s.index * 4u + comp;
                const uint32_t slot64 = (u / 2u) + 1u;
                if (slot64 > out.fau_count) out.fau_count = slot64;
                hw_src = isa::uniform(u);
                return true;
            }
            // Larger or secondary cbufs: load via Buffer descriptor in kTableBuf (entry 2 + buf).
            if (s.buf >= 14u) return fail("cbuf binding out of range");
            const uint32_t byte_off = (s.index * 4u + comp) * 4u;
            if (!emit_load_imm32(kScratchTmp, byte_off)) return false;
            if (!emit(isa::lea_buf_imm(kScratchAddr, isa::reg(kScratchTmp), kTableBuf, 2u + s.buf, 0u))) return false;
            if (!emit(isa::load_i32(tmp_reg, isa::reg(kScratchAddr), 0, true, isa::MemAccess::kNone, 0u, isa::Flow::kWait0)))
                return false;
            if (!emit(isa::nop(isa::Flow::kWait0))) return false;
            hw_src = isa::reg(tmp_reg);
            return true;
        }
        default:
            return fail("unsupported src file");
        }
    }

    bool resolve_dst(const sh::Dst& d, uint32_t lane, uint32_t& dst_reg) {
        switch (d.file) {
        case sh::File::kTemp:
            if (d.index >= 16u || d.index >= mod.temps) return fail("dst temp out of range");
            dst_reg = temp_base[d.index] + lane;
            return true;
        case sh::File::kOutput:
            if (d.index >= mod.outputs.size()) return fail("dst output out of range");
            dst_reg = out_base[d.index] + lane;
            return true;
        default:
            return fail("unsupported dst file");
        }
    }

    bool emit_prologue() {
        // Allocate vec4 register slots for all inputs, outputs, and temps.
        for (uint32_t i = 0; i < mod.inputs.size(); ++i) {
            if (!alloc_vec4(in_base[i])) return false;
        }
        for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
            if (!alloc_vec4(out_base[i])) return false;
        }
        if (mod.temps > 16u) return fail("too many temp registers");
        for (uint32_t i = 0; i < mod.temps; ++i) {
            if (!alloc_vec4(temp_base[i])) return false;
        }

        if (mod.stage == sh::Stage::kVertex) {
            out.preload = kPreloadR59 | kPreloadR60 | kPreloadR61;
            uint32_t attr_slot = 0;
            for (uint32_t i = 0; i < mod.inputs.size(); ++i) {
                const sh::Io& io = mod.inputs[i];
                if (io.sem == sh::Sem::kVertexId) {
                    if (!emit(isa::mov_i32(in_base[i], isa::reg(60)))) return false;
                } else if (io.sem == sh::Sem::kInstanceId) {
                    if (!emit(isa::mov_i32(in_base[i], isa::reg(61)))) return false;
                } else {
                    if (!emit(isa::ld_attr_imm(in_base[i], 4u, isa::VecSize::kV4, isa::RegFmt::kF32,
                                               isa::reg(60), isa::reg(61), kTableIo, attr_slot, 0u)))
                        return false;
                    ++attr_slot;
                }
            }
            out.num_attribs = attr_slot;
            if (attr_slot > 0u) {
                if (!emit(isa::nop(isa::Flow::kWait0))) return false;
            }
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                if (mod.outputs[i].sem != sh::Sem::kPosition) ++out.num_varyings;
            }
        } else if (mod.stage == sh::Stage::kFragment) {
            out.preload = kPreloadR59 | kPreloadR60 | kPreloadR61;
            uint32_t var_slot = 0;
            for (uint32_t i = 0; i < mod.inputs.size(); ++i) {
                const sh::Io& io = mod.inputs[i];
                if (io.sem == sh::Sem::kFragCoord) {
                    // Load pixel coordinates from preloaded r59 (xy packed) and r61 (z/w).
                    if (!emit(isa::mov_i32(in_base[i] + 0u, isa::reg(59)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 1u, isa::reg(59)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 2u, isa::reg(61)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 3u, isa::kImmOneF))) return false;
                } else if (io.interp == sh::Interp::kFlat) {
                    if (!emit(isa::ld_var_flat_imm(in_base[i], 4u, isa::VecSize::kV4, isa::RegFmt::kF32,
                                                   kTableIo, var_slot, 0u)))
                        return false;
                    ++var_slot;
                } else {
                    const auto upd = (var_slot == 0u) ? isa::UpdateMode::kStore : isa::UpdateMode::kRetrieve;
                    if (!emit(isa::ld_var_imm(in_base[i], 4u, isa::VecSize::kV4, isa::RegFmt::kF32,
                                              isa::reg(61), kTableIo, var_slot, isa::SampleMode::kCenter, upd, 0u)))
                        return false;
                    ++var_slot;
                }
            }
            out.num_varyings = var_slot;
            if (var_slot > 0u) {
                if (!emit(isa::nop(isa::Flow::kWait0))) return false;
            }
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                if (mod.outputs[i].sem == sh::Sem::kColor) ++out.num_color_outs;
                if (mod.outputs[i].sem == sh::Sem::kDepth) out.writes_depth = true;
            }
        } else if (mod.stage == sh::Stage::kCompute) {
            out.preload = kPreloadR57 | kPreloadR58 | kPreloadR59 | kPreloadR60;
            for (uint32_t k = 0; k < 3; ++k) out.local_size[k] = mod.local_size[k];
            out.shared_bytes = mod.shared_bytes;
            for (uint32_t i = 0; i < mod.inputs.size(); ++i) {
                const sh::Io& io = mod.inputs[i];
                if (io.sem == sh::Sem::kGlobalId) {
                    if (!emit(isa::mov_i32(in_base[i] + 0u, isa::reg(58)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 1u, isa::reg(59)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 2u, isa::reg(60)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 3u, isa::kImmZero))) return false;
                } else if (io.sem == sh::Sem::kLocalId) {
                    // r57 packs local_id: x in bits 9:0, y in bits 19:10, z in bits 29:20
                    if (!emit_load_imm32(kScratchTmp, 0x3FFu)) return false;
                    if (!emit(isa::lshift_and_i32(in_base[i] + 0u, isa::reg(57), isa::kImmZero, isa::reg(kScratchTmp)))) return false;
                    if (!emit_load_imm32(kScratchVec, 10u)) return false;
                    if (!emit(isa::rshift_and_i32(in_base[i] + 1u, isa::reg(57), isa::reg(kScratchVec), isa::reg(kScratchTmp)))) return false;
                    if (!emit_load_imm32(kScratchVec, 20u)) return false;
                    if (!emit(isa::rshift_and_i32(in_base[i] + 2u, isa::reg(57), isa::reg(kScratchVec), isa::reg(kScratchTmp)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 3u, isa::kImmZero))) return false;
                } else if (io.sem == sh::Sem::kGroupId) {
                    if (!emit(isa::mov_i32(in_base[i] + 0u, isa::reg(58)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 1u, isa::reg(59)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 2u, isa::reg(60)))) return false;
                    if (!emit(isa::mov_i32(in_base[i] + 3u, isa::kImmZero))) return false;
                } else if (io.sem == sh::Sem::kLocalIndex) {
                    if (!emit_load_imm32(kScratchTmp, 0x3FFu)) return false;
                    if (!emit(isa::lshift_and_i32(in_base[i] + 0u, isa::reg(57), isa::kImmZero, isa::reg(kScratchTmp)))) return false;
                }
            }
        }
        return true;
    }

    bool emit_epilogue() {
        if (mod.stage == sh::Stage::kVertex) {
            // Store clip-space position to Buffer 0 in kTableBuf, and user varyings to Buffer 1 in kTableBuf.
            uint32_t var_idx = 0;
            bool stored_any = false;
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                const sh::Io& io = mod.outputs[i];
                if (io.sem == sh::Sem::kPosition) {
                    if (!emit(isa::lea_buf_imm(kScratchAddr, isa::reg(59), kTableBuf, 0u, 0u))) return false;
                    if (!emit(isa::st_buffer_i128(out_base[i], isa::reg(kScratchAddr), 0, 0u, isa::Flow::kWait0)))
                        return false;
                    stored_any = true;
                } else {
                    if (!emit(isa::lea_buf_imm(kScratchAddr, isa::reg(59), kTableBuf, 1u, 0u))) return false;
                    if (!emit(isa::st_buffer_i128(out_base[i], isa::reg(kScratchAddr), int16_t(var_idx * 16u), 0u,
                                                  isa::Flow::kWait0)))
                        return false;
                    ++var_idx;
                    stored_any = true;
                }
            }
            if (stored_any) {
                if (!emit(isa::nop(isa::Flow::kWait0))) return false;
            }
            return emit(isa::nop(isa::Flow::kEnd));
        }
        if (mod.stage == sh::Stage::kFragment) {
            // Find primary color output for ATEST alpha + BLEND writes.
            int32_t first_color = -1;
            uint32_t color_count = 0;
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                if (mod.outputs[i].sem == sh::Sem::kColor) {
                    if (first_color < 0) first_color = int32_t(i);
                    ++color_count;
                }
            }
            const uint8_t alpha_src = (first_color >= 0) ? isa::reg(out_base[uint32_t(first_color)] + 3u) : isa::kImmOneF;
            if (!emit(isa::atest(60u, isa::reg(60), alpha_src, isa::kFauAtestDatum, isa::Flow::kDiscard))) return false;
            if (color_count == 0u) return emit(isa::nop(isa::Flow::kEnd));

            uint32_t emitted = 0;
            for (uint32_t i = 0; i < mod.outputs.size(); ++i) {
                const sh::Io& io = mod.outputs[i];
                if (io.sem != sh::Sem::kColor) continue;
                ++emitted;
                const bool is_last = (emitted == color_count);
                const isa::Flow fl = is_last ? isa::Flow::kEnd : isa::Flow::kNone;
                if (!emit(isa::blend(out_base[i], 4u, isa::VecSize::kV4, isa::RegFmt::kF32,
                                     isa::fau_blend_desc(io.index, 0u), isa::reg(60), 0u, 0u, fl)))
                    return false;
            }
            return true;
        }
        // Compute shader epilogue: wait all outstanding slots and terminate thread.
        return emit(isa::nop(isa::Flow::kWait)) && emit(isa::nop(isa::Flow::kEnd));
    }

    bool emit_dot(const sh::Inst& ins, uint32_t ncomps) {
        const isa::Clamp cl = ins.dst.sat ? isa::Clamp::k0_1 : isa::Clamp::kNone;
        // Accumulate into kScratchTmp, then broadcast to masked dst lanes.
        for (uint32_t k = 0; k < ncomps; ++k) {
            uint8_t s0 = 0, s1 = 0;
            if (!resolve_src(ins.src[0], k, kScratchVec + 0u, s0)) return false;
            if (!resolve_src(ins.src[1], k, kScratchVec + 1u, s1)) return false;
            const isa::Clamp step_cl = (k + 1u == ncomps) ? cl : isa::Clamp::kNone;
            if (k == 0u) {
                if (!emit(isa::fmul_f32(kScratchTmp, s0, s1, ins.src[0].neg, ins.src[0].abs,
                                        ins.src[1].neg, ins.src[1].abs, step_cl)))
                    return false;
            } else {
                if (!emit(isa::fma_f32(kScratchTmp, s0, s1, isa::reg(kScratchTmp), ins.src[0].neg, ins.src[0].abs,
                                       ins.src[1].neg, ins.src[1].abs, false, false, step_cl)))
                    return false;
            }
        }
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!(ins.dst.mask & (1u << c))) continue;
            uint32_t d = 0;
            if (!resolve_dst(ins.dst, c, d)) return false;
            if (!emit(isa::mov_i32(d, isa::reg(kScratchTmp)))) return false;
        }
        return true;
    }

    bool emit_tex(const sh::Inst& ins) {
        out.uses_tex = true;
        isa::TexDim dim = isa::TexDim::k2D;
        uint32_t coord_regs = 2u;
        bool array_en = false;
        switch (ins.target) {
        case sh::TexTarget::k1D:      dim = isa::TexDim::k1D; coord_regs = 1u; break;
        case sh::TexTarget::k2D:
        case sh::TexTarget::kRect:    dim = isa::TexDim::k2D; coord_regs = 2u; break;
        case sh::TexTarget::k3D:      dim = isa::TexDim::k3D; coord_regs = 3u; break;
        case sh::TexTarget::kCube:    dim = isa::TexDim::kCube; coord_regs = 3u; break;
        case sh::TexTarget::k2DArray: dim = isa::TexDim::k2D; coord_regs = 3u; array_en = true; break;
        default: return fail("unsupported texture target");
        }
        isa::TexLod lod = isa::TexLod::kComputed;
        if (ins.op == sh::Op::kTxl) {
            lod = isa::TexLod::kExplicit;
            ++coord_regs;
        } else if (ins.op == sh::Op::kTxb) {
            lod = isa::TexLod::kComputedBias;
            ++coord_regs;
        } else if (ins.op == sh::Op::kTxf) {
            lod = isa::TexLod::kZero;
        }
        if (coord_regs > 4u) coord_regs = 4u;

        // Pack coordinates into staging scratch vec4 (kScratchVec..kScratchVec+coord_regs-1).
        for (uint32_t c = 0; c < coord_regs; ++c) {
            uint8_t s = 0;
            if ((ins.op == sh::Op::kTxl || ins.op == sh::Op::kTxb) && c == coord_regs - 1u) {
                if (!resolve_src(ins.src[1], 0u, kScratchTmp, s)) return false;
            } else {
                if (!resolve_src(ins.src[0], c, kScratchTmp, s)) return false;
            }
            if (!emit(isa::mov_i32(kScratchVec + c, s))) return false;
        }
        // Build 64-bit texture/sampler handle in [kScratchAddr : kScratchAddr+1]:
        // low = texture index (table kTableTex), high = sampler index (table kTableSampler).
        const uint32_t tex_handle = (uint32_t(ins.unit) & 0xFFFFu) | (kTableTex << 28);
        const uint32_t smp_handle = (uint32_t(ins.unit) & 0xFFFFu) | (kTableSampler << 28);
        if (!emit_load_imm32(kScratchAddr + 0u, tex_handle)) return false;
        if (!emit_load_imm32(kScratchAddr + 1u, smp_handle)) return false;

        uint32_t dst_base = 0;
        if (!resolve_dst(ins.dst, 0u, dst_base)) return false;
        if (!emit(isa::tex_single(dst_base, 4u, kScratchVec, coord_regs, isa::reg(kScratchAddr),
                                  dim, ins.dst.mask, isa::TexRegType::kF, true, lod, array_en, false, false, false, 0u)))
            return false;
        return emit(isa::nop(isa::Flow::kWait0));
    }

    bool emit_mem(const sh::Inst& ins) {
        const bool is_shared = (ins.op == sh::Op::kLdS || ins.op == sh::Op::kStS);
        const bool is_store = (ins.op == sh::Op::kStG || ins.op == sh::Op::kStS);

        // Compute byte offset into kScratchTmp.
        uint8_t off_src = 0;
        if (!resolve_src(ins.src[0], 0u, kScratchTmp, off_src)) return false;
        if (off_src != isa::reg(kScratchTmp)) {
            if (!emit(isa::mov_i32(kScratchTmp, off_src))) return false;
        }

        if (is_shared) {
            // Shared memory base comes from FAU Page 1 workgroup_local_pointer + byte offset.
            if (!emit(isa::mov_i32(kScratchAddr + 0u, isa::kFauWlsPtrLo, isa::Flow::kNone, isa::FauPage::kPage1))) return false;
            if (!emit(isa::mov_i32(kScratchAddr + 1u, isa::kFauWlsPtrHi, isa::Flow::kNone, isa::FauPage::kPage1))) return false;
            if (!emit(isa::shaddx_u64(kScratchAddr, isa::reg(kScratchAddr), isa::reg(kScratchTmp), 0u))) return false;
        } else {
            // Storage buffer binding in kTableIo (entry ins.unit): LEA_BUF_IMM gives [kScratchAddr:kScratchAddr+1].
            if (!emit(isa::lea_buf_imm(kScratchAddr, isa::reg(kScratchTmp), kTableIo, ins.unit, 0u))) return false;
            if (!emit(isa::nop(isa::Flow::kWait0))) return false;
        }

        const uint8_t mask = is_store ? ins.dst.mask : ins.dst.mask;
        if (is_store) {
            for (uint32_t c = 0; c < 4u; ++c) {
                if (!(mask & (1u << c))) continue;
                uint8_t v = 0;
                if (!resolve_src(ins.src[1], c, kScratchVec + c, v)) return false;
                if (v != isa::reg(kScratchVec + c)) {
                    if (!emit(isa::mov_i32(kScratchVec + c, v))) return false;
                }
                if (!emit(isa::st_buffer_i32(kScratchVec + c, isa::reg(kScratchAddr), int16_t(c * 4u), 0u))) return false;
            }
            return emit(isa::nop(isa::Flow::kWait0));
        } else {
            for (uint32_t c = 0; c < 4u; ++c) {
                if (!(mask & (1u << c))) continue;
                uint32_t d = 0;
                if (!resolve_dst(ins.dst, c, d)) return false;
                if (!emit(isa::ld_buffer_i32(d, isa::reg(kScratchAddr), int16_t(c * 4u), 0u))) return false;
            }
            return emit(isa::nop(isa::Flow::kWait0));
        }
    }

    bool emit_inst(const sh::Inst& ins) {
        using Op = sh::Op;
        // Handle non-componentwise ops first.
        switch (ins.op) {
        case Op::kNop: return emit(isa::nop());
        case Op::kDp2: return emit_dot(ins, 2u);
        case Op::kDp3: return emit_dot(ins, 3u);
        case Op::kDp4: return emit_dot(ins, 4u);
        case Op::kTex:
        case Op::kTxb:
        case Op::kTxl:
        case Op::kTxf: return emit_tex(ins);
        case Op::kLdG:
        case Op::kStG:
        case Op::kLdS:
        case Op::kStS: return emit_mem(ins);
        case Op::kBarrier:
        case Op::kMemBar: return emit(isa::barrier(7u, isa::Flow::kWait));
        case Op::kKill: {
            out.uses_discard = true;
            out.early_depth = false;
            if (ins.src[0].file == sh::File::kNone) {
                return emit(isa::discard_f32(isa::kImmZero, isa::kImmZero, isa::Cond::kEq));
            }
            uint8_t s0 = 0;
            if (!resolve_src(ins.src[0], 0u, kScratchTmp, s0)) return false;
            return emit(isa::discard_f32(s0, isa::kImmZero, isa::Cond::kNe));
        }
        case Op::kIf: {
            if (cf_depth >= 16u) return fail("control flow nesting too deep");
            uint8_t cond = 0;
            if (!resolve_src(ins.src[0], 0u, kScratchTmp, cond)) return false;
            CfEntry& e = cf[cf_depth++];
            e = CfEntry{};
            e.is_loop = false;
            e.branch_pc = pc();
            // Branch to Else/EndIf if cond == 0 (eq=true).
            return emit(isa::branchz(cond, 0, true, isa::Flow::kReconverge));
        }
        case Op::kElse: {
            if (!cf_depth || cf[cf_depth - 1u].is_loop) return fail("mismatched Else");
            CfEntry& e = cf[cf_depth - 1u];
            const uint32_t jmp_pc = pc();
            // Unconditional jump over Else body: branchz(kImmAllOnes, 0, eq=false)
            if (!emit(isa::branchz(isa::kImmAllOnes, 0, false, isa::Flow::kReconverge))) return false;
            patch_branch(e.branch_pc, pc());
            e.branch_pc = jmp_pc;
            return true;
        }
        case Op::kEndIf: {
            if (!cf_depth || cf[cf_depth - 1u].is_loop) return fail("mismatched EndIf");
            const CfEntry e = cf[--cf_depth];
            patch_branch(e.branch_pc, pc());
            return true;
        }
        case Op::kLoop: {
            if (cf_depth >= 16u) return fail("control flow nesting too deep");
            CfEntry& e = cf[cf_depth++];
            e = CfEntry{};
            e.is_loop = true;
            e.start_pc = pc();
            return true;
        }
        case Op::kBreak: {
            int32_t li = int32_t(cf_depth) - 1;
            while (li >= 0 && !cf[li].is_loop) --li;
            if (li < 0 || cf[li].nbreaks >= 8u) return fail("invalid Break");
            cf[li].breaks[cf[li].nbreaks++] = pc();
            return emit(isa::branchz(isa::kImmAllOnes, 0, false, isa::Flow::kReconverge));
        }
        case Op::kCont: {
            int32_t li = int32_t(cf_depth) - 1;
            while (li >= 0 && !cf[li].is_loop) --li;
            if (li < 0) return fail("invalid Cont");
            const int32_t rel = int32_t(cf[li].start_pc) - int32_t(pc()) - 1;
            return emit(isa::branchz(isa::kImmAllOnes, rel, false, isa::Flow::kReconverge));
        }
        case Op::kEndLoop: {
            if (!cf_depth || !cf[cf_depth - 1u].is_loop) return fail("mismatched EndLoop");
            const CfEntry e = cf[--cf_depth];
            const int32_t back = int32_t(e.start_pc) - int32_t(pc()) - 1;
            if (!emit(isa::branchz(isa::kImmAllOnes, back, false, isa::Flow::kReconverge))) return false;
            for (uint32_t i = 0; i < e.nbreaks; ++i) patch_branch(e.breaks[i], pc());
            return true;
        }
        case Op::kRet:
            return emit_epilogue();
        default:
            break;
        }

        // Component-wise ALU ops under ins.dst.mask.
        const isa::Clamp cl = ins.dst.sat ? isa::Clamp::k0_1 : isa::Clamp::kNone;
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!(ins.dst.mask & (1u << c))) continue;
            uint32_t d = 0;
            if (!resolve_dst(ins.dst, c, d)) return false;

            const uint8_t nsrcs = sh::op_info(ins.op).srcs;
            uint8_t s[3]{};
            for (uint8_t k = 0; k < nsrcs; ++k) {
                if (!resolve_src(ins.src[k], c, kScratchVec + k, s[k])) return false;
            }
            const bool n0 = ins.src[0].neg, a0 = ins.src[0].abs;
            const bool n1 = ins.src[1].neg, a1 = ins.src[1].abs;
            const bool n2 = ins.src[2].neg, a2 = ins.src[2].abs;

            bool ok = true;
            switch (ins.op) {
            case Op::kMov:
                if (n0 || a0 || ins.dst.sat) ok = emit(isa::fadd_f32(d, s[0], isa::kImmZero, n0, a0, false, false, cl));
                else ok = emit(isa::mov_i32(d, s[0]));
                break;
            case Op::kSel:
                ok = emit(isa::mux_i32(d, s[1], s[2], s[0], isa::MuxMode::kIntZero));
                break;
            case Op::kAdd:
                ok = emit(isa::fadd_f32(d, s[0], s[1], n0, a0, n1, a1, cl));
                break;
            case Op::kMul:
                ok = emit(isa::fmul_f32(d, s[0], s[1], n0, a0, n1, a1, cl));
                break;
            case Op::kMad:
                ok = emit(isa::fma_f32(d, s[0], s[1], s[2], n0, a0, n1, a1, n2, a2, cl));
                break;
            case Op::kDiv:
                ok = emit(isa::frcp_f32(kScratchTmp, s[1], n1, a1)) &&
                     emit(isa::fmul_f32(d, s[0], isa::reg(kScratchTmp), n0, a0, false, false, cl));
                break;
            case Op::kMin:
                ok = emit(isa::fmin_f32(d, s[0], s[1], n0, a0, n1, a1, cl));
                break;
            case Op::kMax:
                ok = emit(isa::fmax_f32(d, s[0], s[1], n0, a0, n1, a1, cl));
                break;
            case Op::kRcp:
                ok = emit(isa::frcp_f32(d, s[0], n0, a0));
                break;
            case Op::kRsq:
                ok = emit(isa::frsq_f32(d, s[0], n0, a0));
                break;
            case Op::kSqrt:
                ok = emit(isa::frsq_f32(kScratchTmp, s[0], n0, a0)) &&
                     emit(isa::fmul_f32(d, s[0], isa::reg(kScratchTmp), n0, a0, false, false, cl));
                break;
            case Op::kFloor:
                ok = emit(isa::fround_f32(d, s[0], isa::RoundMode::kRtn, n0, a0));
                break;
            case Op::kCeil:
                ok = emit(isa::fround_f32(d, s[0], isa::RoundMode::kRtp, n0, a0));
                break;
            case Op::kTrunc:
                ok = emit(isa::fround_f32(d, s[0], isa::RoundMode::kRtz, n0, a0));
                break;
            case Op::kRound:
                ok = emit(isa::fround_f32(d, s[0], isa::RoundMode::kRte, n0, a0));
                break;
            case Op::kFract:
                ok = emit(isa::fround_f32(kScratchTmp, s[0], isa::RoundMode::kRtn, n0, a0)) &&
                     emit(isa::fadd_f32(d, s[0], isa::reg(kScratchTmp), n0, a0, true, false, cl));
                break;
            case Op::kSlt:
                ok = emit(isa::fcmp_or_f32(d, s[0], s[1], isa::kImmZero, isa::Cond::kLt, isa::CmpResult::kM1, n0, a0, n1, a1));
                break;
            case Op::kSle:
                ok = emit(isa::fcmp_or_f32(d, s[0], s[1], isa::kImmZero, isa::Cond::kLe, isa::CmpResult::kM1, n0, a0, n1, a1));
                break;
            case Op::kSeq:
                ok = emit(isa::fcmp_or_f32(d, s[0], s[1], isa::kImmZero, isa::Cond::kEq, isa::CmpResult::kM1, n0, a0, n1, a1));
                break;
            case Op::kSne:
                ok = emit(isa::fcmp_or_f32(d, s[0], s[1], isa::kImmZero, isa::Cond::kNe, isa::CmpResult::kM1, n0, a0, n1, a1));
                break;
            case Op::kSge:
                ok = emit(isa::fcmp_or_f32(d, s[0], s[1], isa::kImmZero, isa::Cond::kGe, isa::CmpResult::kM1, n0, a0, n1, a1));
                break;
            case Op::kSgt:
                ok = emit(isa::fcmp_or_f32(d, s[0], s[1], isa::kImmZero, isa::Cond::kGt, isa::CmpResult::kM1, n0, a0, n1, a1));
                break;
            case Op::kIAdd:
                ok = emit(isa::iadd_s32(d, s[0], s[1]));
                break;
            case Op::kISub:
                // s0 - s1 = s0 + (~s1 + 1)
                ok = emit(isa::lshift_xor_i32(kScratchTmp, s[1], isa::kImmZero, isa::kImmAllOnes)) &&
                     emit(isa::iadd_imm_i32(kScratchTmp, isa::reg(kScratchTmp), 1u)) &&
                     emit(isa::iadd_s32(d, s[0], isa::reg(kScratchTmp)));
                break;
            case Op::kINeg:
                ok = emit(isa::lshift_xor_i32(kScratchTmp, s[0], isa::kImmZero, isa::kImmAllOnes)) &&
                     emit(isa::iadd_imm_i32(d, isa::reg(kScratchTmp), 1u));
                break;
            case Op::kIMul:
                ok = emit(isa::imul_i32(d, s[0], s[1]));
                break;
            case Op::kIAbs:
                ok = emit(isa::iabs_s32(d, s[0]));
                break;
            case Op::kShl:
                ok = emit(isa::lshift_or_i32(d, s[0], s[1], isa::kImmZero));
                break;
            case Op::kIShr:
                ok = emit(isa::rshift_and_i32(d, s[0], s[1], isa::kImmAllOnes, true));
                break;
            case Op::kUShr:
                ok = emit(isa::rshift_and_i32(d, s[0], s[1], isa::kImmAllOnes, false));
                break;
            case Op::kAnd:
                ok = emit(isa::lshift_and_i32(d, s[0], isa::kImmZero, s[1]));
                break;
            case Op::kOr:
                ok = emit(isa::lshift_or_i32(d, s[0], isa::kImmZero, s[1]));
                break;
            case Op::kXor:
                ok = emit(isa::lshift_xor_i32(d, s[0], isa::kImmZero, s[1]));
                break;
            case Op::kNot:
                ok = emit(isa::lshift_xor_i32(d, s[0], isa::kImmZero, isa::kImmAllOnes));
                break;
            case Op::kILt:
                ok = emit(isa::icmp_or_s32(d, s[0], s[1], isa::kImmZero, isa::Cond::kLt));
                break;
            case Op::kIGe:
                ok = emit(isa::icmp_or_s32(d, s[0], s[1], isa::kImmZero, isa::Cond::kGe));
                break;
            case Op::kIEq:
                ok = emit(isa::icmp_or_u32(d, s[0], s[1], isa::kImmZero, isa::Cond::kEq));
                break;
            case Op::kINe:
                ok = emit(isa::icmp_or_u32(d, s[0], s[1], isa::kImmZero, isa::Cond::kNe));
                break;
            case Op::kULt:
                ok = emit(isa::icmp_or_u32(d, s[0], s[1], isa::kImmZero, isa::Cond::kLt));
                break;
            case Op::kUGe:
                ok = emit(isa::icmp_or_u32(d, s[0], s[1], isa::kImmZero, isa::Cond::kGe));
                break;
            case Op::kIMin:
                ok = emit(isa::icmp_or_s32(kScratchTmp, s[0], s[1], isa::kImmZero, isa::Cond::kLt)) &&
                     emit(isa::mux_i32(d, s[0], s[1], isa::reg(kScratchTmp)));
                break;
            case Op::kIMax:
                ok = emit(isa::icmp_or_s32(kScratchTmp, s[0], s[1], isa::kImmZero, isa::Cond::kGt)) &&
                     emit(isa::mux_i32(d, s[0], s[1], isa::reg(kScratchTmp)));
                break;
            case Op::kUMin:
                ok = emit(isa::icmp_or_u32(kScratchTmp, s[0], s[1], isa::kImmZero, isa::Cond::kLt)) &&
                     emit(isa::mux_i32(d, s[0], s[1], isa::reg(kScratchTmp)));
                break;
            case Op::kUMax:
                ok = emit(isa::icmp_or_u32(kScratchTmp, s[0], s[1], isa::kImmZero, isa::Cond::kGt)) &&
                     emit(isa::mux_i32(d, s[0], s[1], isa::reg(kScratchTmp)));
                break;
            case Op::kI2F:
                ok = emit(isa::s32_to_f32(d, s[0]));
                break;
            case Op::kU2F:
                ok = emit(isa::u32_to_f32(d, s[0]));
                break;
            case Op::kF2I:
                ok = emit(isa::f32_to_s32(d, s[0], isa::RoundMode::kRtz, n0, a0));
                break;
            case Op::kF2U:
                ok = emit(isa::f32_to_u32(d, s[0], isa::RoundMode::kRtz, n0, a0));
                break;
            default:
                return fail("unsupported shader opcode");
            }
            if (!ok) return false;
        }
        return true;
    }

    bool run() {
        if (mod.stage != sh::Stage::kVertex && mod.stage != sh::Stage::kFragment && mod.stage != sh::Stage::kCompute) {
            return fail("unsupported shader stage");
        }
        out.stage = mod.stage;
        out.early_depth = mod.early_depth || !out.uses_discard;
        if (!emit_prologue()) return false;
        for (size_t i = 0; i < mod.code.size(); ++i) {
            if (!emit_inst(mod.code[i])) return false;
        }
        if (cf_depth != 0u) return fail("unclosed control flow block");
        if (mod.code.empty() || mod.code[mod.code.size() - 1u].op != sh::Op::kRet) {
            if (!emit_epilogue()) return false;
        }
        return true;
    }
};

} // namespace

bool compile_shader(const gpu::shader::Module& mod, CompiledShader& out) {
    out = CompiledShader{};
    Compiler c{mod, out};
    return c.run();
}

} // namespace fb::valhall
