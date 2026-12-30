// PowerVR SGX535 Programmable Fragment IR -> USSE Compiler
// Completely bus-, display-, and OS-agnostic (freestanding C++20).
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/pvr-sgx/usse_internal.h"

namespace pvr::sgx {
namespace {

using detail::reg;
using detail::f32_bits;
using detail::append_insn;
using detail::append_raw;
using detail::emit_packed_epilogue;

// Emit 8-bit packed GL_DECAL blend: dst.rgb = src1.rgb * (1 - src2.a) + src2.rgb * src2.a (1 instruction!).
inline bool emit_packed_decal(CompiledFrag& out, UsseBank dbank, uint8_t dnum,
                              UsseBank b1, uint8_t n1, UsseBank b2, uint8_t n2,
                              uint8_t wmask, bool end) {
    UsseInsn s{};
    s.op = kUsseSopwm;
    s.dst = reg(dbank, dnum);
    s.src[1] = reg(b1, n1);
    s.src[2] = reg(b2, n2);
    s.sop_sel1 = kUsseSopSrc2Alpha;
    s.sop_mod1 = 1u; // 1 - src2.a
    s.sop_sel2 = kUsseSopSrc2Alpha;
    s.sop_mod2 = 0u; // src2.a
    s.sop_cop = kUsseSopAdd;
    s.sop_aop = kUsseSopAdd;
    s.sop_wmask = wmask;
    s.skipinv = 1u;
    s.end = end ? 1u : 0u;
    return append_insn(out, s);
}

// Emit 8-bit packed channel-wise saturating add: dst = sat(s1 + s2) (via SOPWM: sel1=ONE, sel2=ONE).
inline bool emit_packed_add_sat(CompiledFrag& out, UsseBank dbank, uint8_t dnum,
                                UsseBank b1, uint8_t n1, UsseBank b2, uint8_t n2,
                                uint8_t wmask, bool end) {
    UsseInsn s{};
    s.op = kUsseSopwm;
    s.dst = reg(dbank, dnum);
    s.src[1] = reg(b1, n1);
    s.src[2] = reg(b2, n2);
    s.sop_sel1 = kUsseSopZero;
    s.sop_mod1 = 1u; // 1 - 0 = 1.0
    s.sop_sel2 = kUsseSopZero;
    s.sop_mod2 = 1u; // 1 - 0 = 1.0
    s.sop_cop = kUsseSopAdd;
    s.sop_aop = kUsseSopAdd;
    s.sop_wmask = wmask;
    s.skipinv = 1u;
    s.end = end ? 1u : 0u;
    return append_insn(out, s);
}

// Emit pack of 4 floats (`fregs[0..3]` = R,G,B,A) into packed 8888 register (BGRA or RGBA).
bool emit_pack_f32_to_u8(CompiledFrag& out, UsseBank dbank, uint8_t dnum,
                         const uint8_t fregs[4], bool dst_rgba, bool end) {
    // Byte positions in 32-bit LE word:
    // BGRA8888 (kFmt8888): byte 0 = B (ch 2), byte 1 = G (ch 1), byte 2 = R (ch 0), byte 3 = A (ch 3)
    // RGBA8888 (kFmtBgr8888): byte 0 = R (ch 0), byte 1 = G (ch 1), byte 2 = B (ch 2), byte 3 = A (ch 3)
    const uint8_t ch_for_byte[4] = {
        static_cast<uint8_t>(dst_rgba ? 0u : 2u),
        1u,
        static_cast<uint8_t>(dst_rgba ? 2u : 0u),
        3u
    };
    for (uint32_t b = 0; b < 4u; ++b) {
        UsseInsn pk{};
        pk.op = kUssePckU8F32;
        pk.dst = reg(dbank, dnum);
        pk.src[1] = reg(kUsseTemp, fregs[ch_for_byte[b]]);
        pk.src[2] = pk.src[1];
        pk.bytemask = static_cast<uint8_t>(1u << b);
        pk.scale = 1u;
        pk.mask = 1u;
        pk.skipinv = 1u;
        pk.end = (end && b == 3u) ? 1u : 0u;
        if (!append_insn(out, pk)) return false;
    }
    return true;
}

// Emit unpack of packed BGRA8888 register (`src_bank[src_num]`) into 4 floats `r[fbase+0..3]` (R,G,B,A).
bool emit_unpack_u8_to_f32(CompiledFrag& out, uint8_t fbase, uint8_t src_num, bool src_rgba,
                           UsseBank src_bank = kUssePa) {
    const uint8_t byte_for_ch[4] = {
        static_cast<uint8_t>(src_rgba ? 0u : 2u),
        1u,
        static_cast<uint8_t>(src_rgba ? 2u : 0u),
        3u
    };
    for (uint32_t c = 0; c < 4u; ++c) {
        UsseInsn up{};
        up.op = kUsseUnpckF32U8;
        up.dst = reg(kUsseTemp, static_cast<uint8_t>(fbase + c));
        up.src[1] = reg(src_bank, src_num);
        up.src[1].comp = byte_for_ch[c];
        up.src[2] = up.src[1];
        up.bytemask = 0xFu;
        up.scale = 1u;
        up.mask = 1u;
        up.skipinv = 1u;
        if (!append_insn(out, up)) return false;
    }
    return true;
}

} // namespace

// --- Programmable krnl gpu::shader::Module Fragment IR -> SGX535 USSE Compiler ---

bool compile_fragment_ir(const gpu::shader::Module& ir,
                         const BlendDesc& blend, uint32_t blend_const,
                         bool dst_rgba, CompiledFrag& out,
                         uint32_t* fail_reason) {
    namespace S = gpu::shader;
    out = {};
    auto fail = [&](uint32_t code, uint32_t det = 0u) -> bool {
        if (fail_reason) *fail_reason = (code << 16) | (det & 0xFFFFu);
        return false;
    };
    if (ir.stage != S::Stage::kFragment) return fail(1u, static_cast<uint32_t>(ir.stage));
    if (ir.outputs.size() != 1u || ir.outputs[0].sem != S::Sem::kColor || ir.outputs[0].index != 0u) {
        return fail(2u, static_cast<uint32_t>(ir.outputs.size()));
    }
    if (!ir.images.empty() || !ir.sbufs.empty()) return fail(3u);
    constexpr uint32_t kMaxIrTemps = 64u;
    if (ir.temps > kMaxIrTemps) return fail(4u, ir.temps);

    // 1. Inspect inputs, copy-propagated texcoords, texture ops, kill/discard, and constant buffers.
    int color_in = -1;
    uint32_t ntex = 0u;
    uint32_t tex_unit[kMaxFragTexUnits]{};
    uint32_t tex_in[kMaxFragTexUnits]{};
    uint32_t ndep_tex = 0u;
    uint32_t dep_tex_unit[kMaxDepTexUnits]{};
    uint32_t txl_unit_mask = 0u;
    bool     tex_is_dep[kMaxFragInsns]{};
    int cb_buf = -1;
    uint32_t max_cb_idx = 0u;
    bool has_kill = false;
    bool has_deriv = false;
    int temp_from_in[kMaxIrTemps];
    for (uint32_t i = 0; i < kMaxIrTemps; ++i) temp_from_in[i] = -1;

    auto is_zero_imm_x = [&](const S::Src& s) -> bool {
        if (s.file != S::File::kImm || s.rel != S::kNoRel) return false;
        const uint8_t sw = S::swz_comp(s.swizzle, 0);
        if (static_cast<size_t>(s.index) * 4u + sw >= ir.imm.size()) return false;
        const uint32_t b = ir.imm[static_cast<size_t>(s.index) * 4u + sw];
        return (b == 0x00000000u || b == 0x80000000u);
    };

    auto note_src = [&](const S::Src& s) -> bool {
        if (s.rel != S::kNoRel) return false;
        if (s.file == S::File::kConst) {
            if (cb_buf < 0) cb_buf = static_cast<int>(s.buf);
            else if (cb_buf != static_cast<int>(s.buf)) return false;
            if (s.index + 1u > max_cb_idx) max_cb_idx = s.index + 1u;
        }
        return true;
    };

    // Detect `if (cond) { kill; } endif` pattern emitted by GL_ALPHA_TEST / GLSL discard.
    auto is_if_kill = [&](size_t idx, size_t& out_endif) -> bool {
        if (idx + 2u >= ir.code.size()) return false;
        if (ir.code[idx].op != S::Op::kIf) return false;
        size_t j = idx + 1u;
        while (j < ir.code.size() && ir.code[j].op == S::Op::kNop) ++j;
        if (j >= ir.code.size() || ir.code[j].op != S::Op::kKill ||
            ir.code[j].src[0].file != S::File::kNone) {
            return false;
        }
        ++j;
        while (j < ir.code.size() && ir.code[j].op == S::Op::kNop) ++j;
        if (j >= ir.code.size() || ir.code[j].op != S::Op::kEndIf) return false;
        out_endif = j;
        return true;
    };

    for (size_t i = 0; i < ir.code.size(); ++i) {
        const auto& ins = ir.code[i];
        if (ins.dst.rel != S::kNoRel) return fail(5u, static_cast<uint32_t>(ins.op));

        size_t endif_idx = 0u;
        if (is_if_kill(i, endif_idx)) {
            if (!note_src(ins.src[0])) return fail(6u, static_cast<uint32_t>(ins.op));
            has_kill = true;
            i = endif_idx;
            continue;
        }

        // Track simple `mov rT, in[I]` for copy-propagated texcoords.
        if (ins.dst.file == S::File::kTemp && ins.dst.index < kMaxIrTemps) {
            if (ins.op == S::Op::kMov && !ins.dst.sat && ins.src[0].file == S::File::kInput &&
                !ins.src[0].abs && !ins.src[0].neg && ins.src[0].rel == S::kNoRel &&
                S::swz_comp(ins.src[0].swizzle, 0) == 0 && S::swz_comp(ins.src[0].swizzle, 1) == 1 &&
                (ins.dst.mask & 0x3u) == 0x3u) {
                temp_from_in[ins.dst.index] = static_cast<int>(ins.src[0].index);
            } else {
                temp_from_in[ins.dst.index] = -1;
            }
        }

        switch (ins.op) {
            case S::Op::kNop:
            case S::Op::kRet:
            case S::Op::kElse:
            case S::Op::kEndIf:
            case S::Op::kLoop:
            case S::Op::kEndLoop:
            case S::Op::kBreak:
            case S::Op::kCont:
                break;
            case S::Op::kIf:
                if (!note_src(ins.src[0])) return fail(6u, static_cast<uint32_t>(ins.op));
                break;
            case S::Op::kKill:
                if (ins.src[0].file != S::File::kNone && !note_src(ins.src[0])) {
                    return fail(6u, static_cast<uint32_t>(ins.op));
                }
                has_kill = true;
                break;
            case S::Op::kMov:
            case S::Op::kRcp:
            case S::Op::kRsq:
            case S::Op::kSqrt:
            case S::Op::kExp2:
            case S::Op::kLog2:
            case S::Op::kFloor:
            case S::Op::kCeil:
            case S::Op::kFract:
            case S::Op::kSign:
            case S::Op::kDdx:
            case S::Op::kDdy:
                if (ins.op == S::Op::kDdx || ins.op == S::Op::kDdy) has_deriv = true;
                if (!note_src(ins.src[0])) return fail(6u, static_cast<uint32_t>(ins.op));
                break;
            case S::Op::kNot:
                if (!note_src(ins.src[0])) return fail(6u, static_cast<uint32_t>(ins.op));
                break;
            case S::Op::kAdd:
            case S::Op::kMul:
            case S::Op::kDiv:
            case S::Op::kPow:
            case S::Op::kMin:
            case S::Op::kMax:
            case S::Op::kDp2:
            case S::Op::kDp3:
            case S::Op::kDp4:
            case S::Op::kSlt:
            case S::Op::kSle:
            case S::Op::kSge:
            case S::Op::kSgt:
            case S::Op::kSeq:
            case S::Op::kSne:
            case S::Op::kAnd:
            case S::Op::kOr:
            case S::Op::kXor:
                if (!note_src(ins.src[0]) || !note_src(ins.src[1])) return fail(6u, static_cast<uint32_t>(ins.op));
                break;
            case S::Op::kMad:
            case S::Op::kSel:
                if (!note_src(ins.src[0]) || !note_src(ins.src[1]) || !note_src(ins.src[2])) {
                    return fail(6u, static_cast<uint32_t>(ins.op));
                }
                break;
            case S::Op::kTex:
            case S::Op::kTxp:
            case S::Op::kTxl: {
                const bool is_cube = (ins.target == S::TexTarget::kCube);
                if ((ins.target != S::TexTarget::k2D && !is_cube) || S::has_tex_offset(ins)) {
                    return fail(7u, static_cast<uint32_t>(ins.target));
                }
                if (ins.op == S::Op::kTxl) {
                    // Support explicit-LOD 0.0 lookups (e.g. textureLod(u_src, uv, 0.0)); pipe_ops.cc verifies
                    // the bound texture is non-mipmapped (nlevels == 1) so SMP2D/TAG samples level 0 directly.
                    if (!is_zero_imm_x(ins.src[1]) || ins.unit >= 32u) {
                        return fail(13u, static_cast<uint32_t>(ins.op));
                    }
                    txl_unit_mask |= 1u << ins.unit;
                }
                if (ins.src[0].rel != S::kNoRel) {
                    return fail(8u, static_cast<uint32_t>(ins.src[0].file));
                }
                int src_in = -1;
                if (!is_cube && !ins.src[0].abs && !ins.src[0].neg &&
                    S::swz_comp(ins.src[0].swizzle, 0) == 0 && S::swz_comp(ins.src[0].swizzle, 1) == 1) {
                    if (ins.src[0].file == S::File::kInput) {
                        src_in = static_cast<int>(ins.src[0].index);
                    } else if (ins.src[0].file == S::File::kTemp && ins.src[0].index < kMaxIrTemps) {
                        src_in = temp_from_in[ins.src[0].index];
                    }
                }
                if (src_in >= 0) {
                    for (uint32_t t = 0; t < ntex; ++t) {
                        if (tex_unit[t] == ins.unit && tex_in[t] != static_cast<uint32_t>(src_in)) {
                            src_in = -1;
                            break;
                        }
                    }
                }
                if (src_in >= 0) {
                    bool found = false;
                    for (uint32_t t = 0; t < ntex; ++t) {
                        if (tex_unit[t] == ins.unit) {
                            found = true;
                            break;
                        }
                    }
                    if (!found) {
                        if (ntex >= kMaxFragTexUnits) return fail(12u, ntex);
                        tex_unit[ntex] = ins.unit;
                        tex_in[ntex]   = static_cast<uint32_t>(src_in);
                        ++ntex;
                    }
                } else {
                    // Dependent texture read (e.g. Quake 1 water warp `TEX tc1, tc0, texture[0], 2D`):
                    // sample in USSE via SMP2D + WDF using a 3-dword SA texture descriptor {ctl, fmt, addr}.
                    if (i >= kMaxFragInsns || !note_src(ins.src[0])) {
                        return fail(10u, static_cast<uint32_t>(ins.src[0].file));
                    }
                    bool found = false;
                    for (uint32_t dt = 0; dt < ndep_tex; ++dt) {
                        if (dep_tex_unit[dt] == ins.unit) {
                            found = true;
                            break;
                        }
                    }
                    if (!found) {
                        if (ndep_tex >= kMaxDepTexUnits) return fail(10u, 0x100u | ndep_tex);
                        dep_tex_unit[ndep_tex++] = ins.unit;
                    }
                    tex_is_dep[i] = true;
                }
                break;
            }
            default:
                return fail(13u, static_cast<uint32_t>(ins.op));
        }
    }

    if (max_cb_idx * 4u > kMaxFragSaDwords) return fail(14u, max_cb_idx);

    // Find a single color input if any non-tex instruction reads a non-texcoord File::kInput.
    auto is_tex_input = [&](uint32_t in_idx) -> bool {
        for (uint32_t t = 0; t < ntex; ++t) {
            if (tex_in[t] == in_idx) return true;
        }
        return false;
    };
    for (size_t i = 0; i < ir.code.size(); ++i) {
        const auto& ins = ir.code[i];
        if ((ins.op == S::Op::kTex || ins.op == S::Op::kTxp || ins.op == S::Op::kTxl) &&
            !(i < kMaxFragInsns && tex_is_dep[i])) continue;
        // Skip pure copy-prop moves of a texcoord input into a temp.
        if (ins.op == S::Op::kMov && ins.src[0].file == S::File::kInput && is_tex_input(ins.src[0].index)) {
            continue;
        }
        for (uint32_t k = 0; k < 3u; ++k) {
            if (ins.src[k].file == S::File::kInput) {
                if (color_in < 0) color_in = static_cast<int>(ins.src[k].index);
                else if (color_in != static_cast<int>(ins.src[k].index)) {
                    return fail(15u, ins.src[k].index);
                }
            }
        }
    }

    // Reject unsupported system-value fragment inputs (kFragCoord, kFrontFace, kPrimitiveId, etc.).
    auto supported_input_sem = [](S::Sem sem) -> bool {
        return sem == S::Sem::kGeneric || sem == S::Sem::kColor ||
               sem == S::Sem::kTexCoord || sem == S::Sem::kFog ||
               sem == S::Sem::kPointCoord;
    };
    for (uint32_t t = 0; t < ntex; ++t) {
        if (tex_in[t] >= ir.inputs.size() || !supported_input_sem(ir.inputs[tex_in[t]].sem)) {
            return fail(15u, 0x100u | tex_in[t]);
        }
    }
    if (color_in >= 0) {
        const uint32_t ci = static_cast<uint32_t>(color_in);
        if (ci >= ir.inputs.size() || !supported_input_sem(ir.inputs[ci].sem)) {
            return fail(15u, 0x200u | ci);
        }
    }

    out.uses_color  = (color_in >= 0);
    out.color_unpacked_f32 = false; // Packed U8888 for SOPWM fast path; enabled below for general float path
    out.has_kill    = has_kill;
    out.color_input = (color_in >= 0) ? static_cast<uint32_t>(color_in) : 0u;
    out.ntex        = ntex;
    for (uint32_t t = 0; t < ntex; ++t) {
        out.tex_unit[t]  = tex_unit[t];
        out.tex_input[t] = tex_in[t];
    }
    uint32_t sa_cur = 0u;
    if (cb_buf >= 0 && max_cb_idx > 0u) {
        out.cb_buf        = static_cast<uint16_t>(cb_buf);
        out.cb_vec4_count = max_cb_idx;
        sa_cur            = max_cb_idx * 4u;
    }
    out.ndep_tex = ndep_tex;
    out.txl_unit_mask = txl_unit_mask;
    for (uint32_t dt = 0; dt < ndep_tex; ++dt) {
        out.dep_tex_unit[dt] = dep_tex_unit[dt];
        out.dep_tex_sa[dt]   = sa_cur;
        sa_cur += 3u;
    }
    if (sa_cur > 16u) sa_cur = (sa_cur + 3u) & ~3u; // Ensure valid PDS DMA burst factorization
    if (sa_cur > 32u) return fail(14u, sa_cur);
    out.sa_dwords = sa_cur;

    // 1b. Per-channel symbolic packed 8-bit SOPWM fast path for fixed-function 1/2/3-tex modulate,
    //     lightmap 2x, and GL_DECAL (handles gl_glsl.cc's scalar `mask=0x1` alpha ops + cross-channel swizzles!).
    //     Reduces Quake 1 world/lightmap/fullbright/model/HUD shaders from ~60 float insns & 44 temps -> 2-5 insns & 4 temps!
    if (dst_rgba) out.fast_bail = 0x01000000u;
    else if (has_kill) out.fast_bail = 0x02000000u;
    else if (ndep_tex > 0u || has_deriv) out.fast_bail = 0x05000000u | ndep_tex;
    else if (cb_buf >= 0) out.fast_bail = 0x03000000u | (max_cb_idx & 0xFFFFu);
    else if (ntex == 0u || ntex > 3u || ir.temps > 24u) out.fast_bail = 0x04000000u | ntex;
    else {
        // Symbolic packed value: base expression + optional GL_DECAL layer (mix(base, tex[decal_slot], tex[decal_slot].a))
        // plus intermediate tags for mix() lowering: (tex - base), (tex - base)*tex.a, (1 - tex.a), base*(1 - tex.a), tex*tex.a.
        enum PackBase : uint8_t {
            kPxNone = 0,
            kPxColor, kPxTex0, kPxTex1, kPxTex2,
            kPxTex0x2, kPxTex1x2, kPxColorx2,
            kPxTex0Color, kPxTex1Color, kPxTex2Color,
            kPxTex0Tex1, kPxTex0Tex1Color,
            kPxTex0Colorx2, kPxTex1Colorx2, kPxTex0Tex1x2, kPxTex0Tex1Colorx2,
            kPxConst0, kPxConst1, kPxConst2,
            kPxDiffT1, kPxDiffT2,             // tex1 - base, tex2 - base (base in .aux)
            kPxScaledDiffT1, kPxScaledDiffT2, // (tex - base) * tex.a (base in .aux)
            kPxInvT1A, kPxInvT2A,             // 1.0 - tex.a
            kPxBaseInvT1A, kPxBaseInvT2A,     // base * (1.0 - tex.a) (base in .aux)
            kPxTex1MulA, kPxTex2MulA,         // tex * tex.a
            kPxDecalT1, kPxDecalT2,           // mix(base, tex, tex.a) (base in .aux)
        };
        struct PackVal {
            PackBase k = kPxNone;
            PackBase aux = kPxNone; // base expression for diff/decal forms
            bool operator==(const PackVal& o) const { return k == o.k && aux == o.aux; }
            bool operator!=(const PackVal& o) const { return !(*this == o); }
        };
        auto imm_ch = [&](const S::Src& s, uint32_t c) -> PackVal {
            if (s.file != S::File::kImm || s.neg || s.abs) return {};
            const uint8_t sw = S::swz_comp(s.swizzle, c);
            if (static_cast<size_t>(s.index) * 4u + sw >= ir.imm.size()) return {};
            const uint32_t b = ir.imm[static_cast<size_t>(s.index) * 4u + sw];
            if (b == 0x00000000u) return {kPxConst0, kPxNone};
            if (b == 0x3F800000u) return {kPxConst1, kPxNone};
            if (b == 0x40000000u) return {kPxConst2, kPxNone};
            return {};
        };
        auto is_simple_base = [](PackBase k) -> bool {
            return k >= kPxColor && k <= kPxTex0Tex1Colorx2;
        };
        auto mul_ch = [&](PackVal a, PackVal b) -> PackVal {
            if (a.k == kPxConst1) return b;
            if (b.k == kPxConst1) return a;
            // (tex - base) * tex.a
            if (a.k == kPxDiffT1 && b.k == kPxTex1) return {kPxScaledDiffT1, a.aux};
            if (b.k == kPxDiffT1 && a.k == kPxTex1) return {kPxScaledDiffT1, b.aux};
            if (a.k == kPxDiffT2 && b.k == kPxTex2) return {kPxScaledDiffT2, a.aux};
            if (b.k == kPxDiffT2 && a.k == kPxTex2) return {kPxScaledDiffT2, b.aux};
            // base * (1 - tex.a)
            if (a.k == kPxInvT1A && is_simple_base(b.k)) return {kPxBaseInvT1A, b.k};
            if (b.k == kPxInvT1A && is_simple_base(a.k)) return {kPxBaseInvT1A, a.k};
            if (a.k == kPxInvT2A && is_simple_base(b.k)) return {kPxBaseInvT2A, b.k};
            if (b.k == kPxInvT2A && is_simple_base(a.k)) return {kPxBaseInvT2A, a.k};
            // tex * tex.a
            if (a.k == kPxTex1 && b.k == kPxTex1) return {kPxTex1MulA, kPxNone};
            if (a.k == kPxTex2 && b.k == kPxTex2) return {kPxTex2MulA, kPxNone};
            if (a.aux != kPxNone || b.aux != kPxNone) return {};
            auto is_pair = [](PackBase x, PackBase y, PackBase p, PackBase q) -> bool {
                return (x == p && y == q) || (x == q && y == p);
            };
            const PackBase ak = a.k, bk = b.k;
            if (is_pair(ak, bk, kPxColor, kPxTex0)) return {kPxTex0Color, kPxNone};
            if (is_pair(ak, bk, kPxColor, kPxTex1)) return {kPxTex1Color, kPxNone};
            if (is_pair(ak, bk, kPxColor, kPxTex2)) return {kPxTex2Color, kPxNone};
            if (is_pair(ak, bk, kPxTex0, kPxTex1)) return {kPxTex0Tex1, kPxNone};
            if (is_pair(ak, bk, kPxTex0Color, kPxTex1)) return {kPxTex0Tex1Color, kPxNone};
            if (is_pair(ak, bk, kPxTex1Color, kPxTex0)) return {kPxTex0Tex1Color, kPxNone};
            if (is_pair(ak, bk, kPxColor, kPxTex0Tex1)) return {kPxTex0Tex1Color, kPxNone};
            if (is_pair(ak, bk, kPxTex0, kPxConst2)) return {kPxTex0x2, kPxNone};
            if (is_pair(ak, bk, kPxTex1, kPxConst2)) return {kPxTex1x2, kPxNone};
            if (is_pair(ak, bk, kPxColor, kPxConst2)) return {kPxColorx2, kPxNone};
            if (is_pair(ak, bk, kPxTex0Color, kPxConst2)) return {kPxTex0Colorx2, kPxNone};
            if (is_pair(ak, bk, kPxTex1Color, kPxConst2)) return {kPxTex1Colorx2, kPxNone};
            if (is_pair(ak, bk, kPxTex0Tex1, kPxConst2)) return {kPxTex0Tex1x2, kPxNone};
            if (is_pair(ak, bk, kPxTex0Tex1Color, kPxConst2)) return {kPxTex0Tex1Colorx2, kPxNone};
            if (is_pair(ak, bk, kPxTex0x2, kPxColor)) return {kPxTex0Colorx2, kPxNone};
            if (is_pair(ak, bk, kPxTex0x2, kPxTex1)) return {kPxTex0Tex1x2, kPxNone};
            if (is_pair(ak, bk, kPxTex1x2, kPxColor)) return {kPxTex1Colorx2, kPxNone};
            if (is_pair(ak, bk, kPxTex1x2, kPxTex0)) return {kPxTex0Tex1x2, kPxNone};
            return {};
        };
        auto add_ch = [&](PackVal a, PackVal b) -> PackVal {
            if (a.k == kPxConst0) return b;
            if (b.k == kPxConst0) return a;
            // base + (tex - base)*tex.a -> mix(base, tex, tex.a)
            if (a.k == kPxScaledDiffT1 && b.k == a.aux) return {kPxDecalT1, a.aux};
            if (b.k == kPxScaledDiffT1 && a.k == b.aux) return {kPxDecalT1, b.aux};
            if (a.k == kPxScaledDiffT2 && b.k == a.aux) return {kPxDecalT2, a.aux};
            if (b.k == kPxScaledDiffT2 && a.k == b.aux) return {kPxDecalT2, b.aux};
            // base*(1 - tex.a) + tex*tex.a -> mix(base, tex, tex.a)
            if (a.k == kPxBaseInvT1A && b.k == kPxTex1MulA) return {kPxDecalT1, a.aux};
            if (b.k == kPxBaseInvT1A && a.k == kPxTex1MulA) return {kPxDecalT1, b.aux};
            if (a.k == kPxBaseInvT2A && b.k == kPxTex2MulA) return {kPxDecalT2, a.aux};
            if (b.k == kPxBaseInvT2A && a.k == kPxTex2MulA) return {kPxDecalT2, b.aux};
            if (a == b && a.aux == kPxNone) {
                if (a.k == kPxTex0) return {kPxTex0x2, kPxNone};
                if (a.k == kPxColor) return {kPxColorx2, kPxNone};
                if (a.k == kPxTex0Color) return {kPxTex0Colorx2, kPxNone};
                if (a.k == kPxTex0Tex1) return {kPxTex0Tex1x2, kPxNone};
                if (a.k == kPxTex0Tex1Color) return {kPxTex0Tex1Colorx2, kPxNone};
            }
            return {};
        };
        PackVal tv[24][4]{};
        PackVal ov[4]{};
        bool fast_ok = true;
        auto eval_ch_raw = [&](const S::Src& s, uint32_t c) -> PackVal {
            if (s.abs) return {};
            if (s.file == S::File::kImm) return s.neg ? PackVal{} : imm_ch(s, c);
            const uint8_t sw = S::swz_comp(s.swizzle, c);
            if (s.file == S::File::kInput && static_cast<int>(s.index) == color_in) {
                return (sw == c || c == 0u || sw == 3u) ? PackVal{kPxColor, kPxNone} : PackVal{};
            }
            if (s.file == S::File::kTemp && s.index < 24u) return tv[s.index][sw];
            if (s.file == S::File::kOutput) return ov[sw];
            return {};
        };
        auto eval_ch = [&](const S::Src& s, uint32_t c) -> PackVal {
            return s.neg ? PackVal{} : eval_ch_raw(s, c);
        };
        auto set_ch = [&](const S::Dst& d, uint32_t c, PackVal v) -> bool {
            if (v.k == kPxNone) return false;
            if (d.file == S::File::kTemp && d.index < 24u) {
                tv[d.index][c] = v;
                return true;
            }
            if (d.file == S::File::kOutput) {
                ov[c] = v;
                return true;
            }
            return false;
        };
        for (size_t i = 0; i < ir.code.size() && fast_ok; ++i) {
            const auto& ins = ir.code[i];
            if (ins.op == S::Op::kNop || ins.op == S::Op::kRet) continue;
            if (ins.op == S::Op::kMov && ins.src[0].file == S::File::kInput && is_tex_input(ins.src[0].index)) {
                continue;
            }
            if (ins.op == S::Op::kTex || ins.op == S::Op::kTxp || ins.op == S::Op::kTxl) {
                uint32_t slot = 0u;
                for (; slot < ntex; ++slot) {
                    if (tex_unit[slot] == ins.unit) break;
                }
                const PackVal te = { (slot == 0u) ? kPxTex0 : (slot == 1u ? kPxTex1 : kPxTex2), kPxNone };
                if (slot >= ntex) { fast_ok = false; break; }
                for (uint32_t c = 0; c < 4u; ++c) {
                    if (((ins.dst.mask >> c) & 1u) && !set_ch(ins.dst, c, te)) { fast_ok = false; break; }
                }
                continue;
            }
            PackVal res[4]{};
            for (uint32_t c = 0; c < 4u; ++c) {
                if (!((ins.dst.mask >> c) & 1u)) continue;
                if (ins.op == S::Op::kMov) {
                    res[c] = eval_ch(ins.src[0], c);
                } else if (ins.op == S::Op::kMul) {
                    res[c] = mul_ch(eval_ch(ins.src[0], c), eval_ch(ins.src[1], c));
                } else if (ins.op == S::Op::kAdd) {
                    if (ins.src[0].neg != ins.src[1].neg) {
                        const S::Src& ps = ins.src[0].neg ? ins.src[1] : ins.src[0];
                        const S::Src& ns = ins.src[0].neg ? ins.src[0] : ins.src[1];
                        const PackVal pv = eval_ch_raw(ps, c);
                        const PackVal nv = eval_ch_raw(ns, c);
                        if (pv.k == kPxConst1 && nv.k == kPxTex1) res[c] = {kPxInvT1A, kPxNone};
                        else if (pv.k == kPxConst1 && nv.k == kPxTex2) res[c] = {kPxInvT2A, kPxNone};
                        else if (pv.k == kPxTex1 && is_simple_base(nv.k)) res[c] = {kPxDiffT1, nv.k};
                        else if (pv.k == kPxTex2 && is_simple_base(nv.k)) res[c] = {kPxDiffT2, nv.k};
                    } else {
                        res[c] = add_ch(eval_ch(ins.src[0], c), eval_ch(ins.src[1], c));
                    }
                } else if (ins.op == S::Op::kMad) {
                    const PackVal m = mul_ch(eval_ch(ins.src[0], c), eval_ch(ins.src[1], c));
                    res[c] = add_ch(m, eval_ch(ins.src[2], c));
                } else if (ins.op == S::Op::kMin) {
                    const PackVal a = eval_ch(ins.src[0], c), b = eval_ch(ins.src[1], c);
                    res[c] = (b.k == kPxConst1) ? a : (a.k == kPxConst1 ? b : PackVal{});
                } else if (ins.op == S::Op::kMax) {
                    const PackVal a = eval_ch(ins.src[0], c), b = eval_ch(ins.src[1], c);
                    res[c] = (b.k == kPxConst0) ? a : (a.k == kPxConst0 ? b : PackVal{});
                } else {
                    out.fast_bail = 0x05000000u | (static_cast<uint32_t>(ins.op) << 8) | ins.dst.mask;
                    fast_ok = false;
                    break;
                }
                if (res[c].k == kPxNone) {
                    const PackVal sa = eval_ch(ins.src[0], c);
                    const PackVal sb = eval_ch(ins.src[1], c);
                    out.fast_bail = 0x06000000u | (static_cast<uint32_t>(ins.op) << 16) |
                                    (static_cast<uint32_t>(sa.k & 0x1Fu) << 11) |
                                    (static_cast<uint32_t>(sb.k & 0x1Fu) << 6) |
                                    (c << 4) | ins.dst.mask;
                    fast_ok = false;
                    break;
                }
            }
            if (!fast_ok) break;
            for (uint32_t c = 0; c < 4u; ++c) {
                if (((ins.dst.mask >> c) & 1u) && !set_ch(ins.dst, c, res[c])) { fast_ok = false; break; }
            }
        }

        auto emit_mod_wm = [](CompiledFrag& f, UsseBank db, uint8_t dn, UsseBank b1, uint8_t n1,
                              UsseBank b2, uint8_t n2, uint8_t wm) -> bool {
            UsseInsn s{};
            s.op = kUsseSopwm;
            s.dst = reg(db, dn);
            s.src[1] = reg(b1, n1);
            s.src[2] = reg(b2, n2);
            s.sop_sel1 = kUsseSopSrc2;
            s.sop_sel2 = kUsseSopZero;
            s.sop_cop = kUsseSopAdd;
            s.sop_aop = kUsseSopAdd;
            s.sop_wmask = wm;
            s.skipinv = 1u;
            return append_insn(f, s);
        };
        // SGX535 SOPWM write-mask nibble is bit-reversed: bit3=R(0x8), bit2=G(0x4), bit1=B(0x2), bit0=A(0x1).
        constexpr uint8_t kSopWmRgb   = 0xEu;
        constexpr uint8_t kSopWmAlpha = 0x1u;
        auto emit_copy_a = [&](CompiledFrag& f, UsseBank b1, uint8_t n1) -> bool {
            UsseInsn s{};
            s.op = kUsseSopwm;
            s.dst = reg(kUsseTemp, 0u);
            s.src[1] = reg(b1, n1);
            s.src[2] = reg(b1, n1);
            s.sop_sel1 = kUsseSopZero;
            s.sop_mod1 = 1u; // 1.0
            s.sop_sel2 = kUsseSopZero;
            s.sop_cop = kUsseSopAdd;
            s.sop_aop = kUsseSopAdd;
            s.sop_wmask = kSopWmAlpha;
            s.skipinv = 1u;
            return append_insn(f, s);
        };
        const PackVal out_rgb = (ov[0] == ov[1] && ov[1] == ov[2]) ? ov[0] : PackVal{};
        const PackVal out_a   = ov[3];
        const bool is_decal   = (out_rgb.k == kPxDecalT1 || out_rgb.k == kPxDecalT2);
        const PackBase core_rgb = is_decal ? out_rgb.aux : out_rgb.k;
        const bool core_supported = (core_rgb == kPxTex0 || core_rgb == kPxTex0x2 ||
                                     (core_rgb >= kPxTex0Color && core_rgb <= kPxTex0Tex1Colorx2));
        if (fast_ok && !core_supported) {
            out.fast_bail = 0x07000000u | (static_cast<uint32_t>(ov[0].k) << 12) |
                            (static_cast<uint32_t>(ov[1].k) << 8) | (static_cast<uint32_t>(ov[2].k) << 4) |
                            static_cast<uint32_t>(ov[3].k);
        }
        if (fast_ok && core_supported && out_a.aux == kPxNone &&
            (out_a.k == core_rgb || out_a.k == kPxColor || out_a.k == kPxTex0 || out_a.k == kPxTex1 ||
             out_a.k == kPxTex2 || out_a.k == kPxTex0Color || out_a.k == kPxTex1Color ||
             out_a.k == kPxTex2Color || out_a.k == kPxTex0Tex1 || out_a.k == kPxTex0Tex1Color ||
             out_a.k == kPxConst1)) {
            CompiledFrag fast{};
            fast.uses_color    = out.uses_color;
            fast.color_input   = out.color_input;
            fast.ntex          = ntex;
            fast.txl_unit_mask = txl_unit_mask;
            for (uint32_t t = 0; t < ntex; ++t) {
                fast.tex_unit[t]  = out.tex_unit[t];
                fast.tex_input[t] = out.tex_input[t];
            }
            fast.ntemps = 4u;
            bool ok = true;
            if (core_rgb == kPxTex0) {
                UsseInsn mv{};
                mv.op = kUsseMov;
                mv.dst = reg(kUsseTemp, 0u);
                mv.src[1] = reg(kUssePa, 1u);
                mv.mask = 1u;
                mv.skipinv = 1u;
                ok = append_insn(fast, mv);
            } else if (core_rgb == kPxTex0x2) {
                ok = emit_packed_add_sat(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 1u,
                                         out_a.k == kPxTex0x2 ? 0xFu : kSopWmRgb, false);
                if (ok && out_a.k != kPxTex0x2) ok = emit_copy_a(fast, kUssePa, 1u);
            } else if (core_rgb == kPxTex0Color) {
                ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 0u, 0xFu);
            } else if (core_rgb == kPxTex0Colorx2) {
                ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 0u, 0xFu) &&
                     emit_packed_add_sat(fast, kUsseTemp, 0u, kUsseTemp, 0u, kUsseTemp, 0u,
                                         out_a.k == kPxTex0Colorx2 ? 0xFu : kSopWmRgb, false);
            } else if (core_rgb == kPxTex0Tex1) {
                ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 2u, 0xFu);
            } else if (core_rgb == kPxTex0Tex1x2) {
                ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 2u, 0xFu) &&
                     emit_packed_add_sat(fast, kUsseTemp, 0u, kUsseTemp, 0u, kUsseTemp, 0u,
                                         out_a.k == kPxTex0Tex1x2 ? 0xFu : kSopWmRgb, false);
            } else if (core_rgb == kPxTex0Tex1Color) {
                ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 2u, 0xFu) &&
                     emit_mod_wm(fast, kUsseTemp, 0u, kUsseTemp, 0u, kUssePa, 0u, 0xFu);
            } else if (core_rgb == kPxTex0Tex1Colorx2) {
                ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 2u, 0xFu) &&
                     emit_mod_wm(fast, kUsseTemp, 0u, kUsseTemp, 0u, kUssePa, 0u, 0xFu) &&
                     emit_packed_add_sat(fast, kUsseTemp, 0u, kUsseTemp, 0u, kUsseTemp, 0u,
                                         out_a.k == kPxTex0Tex1Colorx2 ? 0xFu : kSopWmRgb, false);
            }
            if (ok && is_decal) {
                const uint8_t dpa = (out_rgb.k == kPxDecalT1) ? 2u : 3u; // pa2 = tex1, pa3 = tex2
                ok = emit_packed_decal(fast, kUsseTemp, 0u, kUsseTemp, 0u, kUssePa, dpa, kSopWmRgb, false);
            }
            if (ok) {
                const PackBase base_rgb = (core_rgb == kPxTex0x2) ? kPxTex0 :
                                          (core_rgb == kPxTex0Colorx2) ? kPxTex0Color :
                                          (core_rgb == kPxTex0Tex1x2) ? kPxTex0Tex1 :
                                          (core_rgb == kPxTex0Tex1Colorx2) ? kPxTex0Tex1Color : core_rgb;
                if (out_a.k != core_rgb && out_a.k != base_rgb) {
                    if (out_a.k == kPxColor) ok = emit_copy_a(fast, kUssePa, 0u);
                    else if (out_a.k == kPxTex0) ok = emit_copy_a(fast, kUssePa, 1u);
                    else if (out_a.k == kPxTex1) ok = emit_copy_a(fast, kUssePa, 2u);
                    else if (out_a.k == kPxTex2) ok = emit_copy_a(fast, kUssePa, 3u);
                    else if (out_a.k == kPxTex0Color) ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 0u, kSopWmAlpha);
                    else if (out_a.k == kPxTex1Color) ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 2u, kUssePa, 0u, kSopWmAlpha);
                    else if (out_a.k == kPxTex2Color) ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 3u, kUssePa, 0u, kSopWmAlpha);
                    else if (out_a.k == kPxTex0Tex1) ok = emit_mod_wm(fast, kUsseTemp, 0u, kUssePa, 1u, kUssePa, 2u, kSopWmAlpha);
                    else if (out_a.k == kPxConst1) {
                        UsseInsn pk{};
                        pk.op = kUssePckU8F32;
                        pk.dst = reg(kUsseTemp, 0u);
                        pk.src[1] = reg(kUsseConst, kUsseCOne);
                        pk.src[2] = pk.src[1];
                        pk.bytemask = 0x8u; // alpha byte = 0xFF
                        pk.scale = 1u;
                        pk.mask = 1u;
                        pk.skipinv = 1u;
                        ok = append_insn(fast, pk);
                    }
                    else ok = false;
                }
            }
            if (ok && emit_packed_epilogue(fast, kUsseTemp, 0u, blend, blend_const, 1u) &&
                usse_program_has_end(fast.code, fast.ninsns)) {
                fast.ntemps = (fast.ntemps + 3u) & ~3u;
                if (fast.ntemps < 4u) fast.ntemps = 4u;
                out = fast;
                return true;
            }
        }
    }

    // 2. Per-scalar-channel liveness-based register allocation in temporary bank r[]:
    //   On the general float path, iterate kTexCoord / kGeneric inputs as 4 raw unclamped F32 floats
    //   in pa[0..3] (full IEEE-754 precision for GLSL varyings, negative KIL coords, dFdx/dFdy,
    //   and dependent UVs), while keeping kColor / kPointCoord on the proven packed U8888 pa[0] path!
    out.color_unpacked_f32 = (color_in >= 0) &&
                             (ir.inputs[color_in].sem == S::Sem::kTexCoord ||
                              ir.inputs[color_in].sem == S::Sem::kGeneric);

    const uint8_t r_cin   = 0u;
    const uint8_t r_temps = static_cast<uint8_t>((out.uses_color && !out.color_unpacked_f32) ? 4u : 0u);

    constexpr uint32_t kOutVirtBase    = kMaxIrTemps * 4u;
    constexpr uint32_t kMaxVirtScalars = kOutVirtBase + 4u;
    int32_t scalar_first[kMaxVirtScalars];
    int32_t scalar_last[kMaxVirtScalars];
    for (uint32_t v = 0u; v < kMaxVirtScalars; ++v) {
        scalar_first[v] = -1;
        scalar_last[v]  = -1;
    }
    auto touch_temp = [&](uint32_t t_idx, uint32_t comp, int32_t pc) {
        if (t_idx >= kMaxIrTemps || comp >= 4u) return;
        const uint32_t v = t_idx * 4u + comp;
        if (scalar_first[v] < 0 || pc < scalar_first[v]) scalar_first[v] = pc;
        if (pc > scalar_last[v]) scalar_last[v] = pc;
    };
    const int32_t end_pc = static_cast<int32_t>(ir.code.size());
    auto touch_out = [&](uint32_t comp, int32_t pc) {
        if (comp >= 4u) return;
        const uint32_t v = kOutVirtBase + comp;
        if (scalar_first[v] < 0 || pc < scalar_first[v]) scalar_first[v] = pc;
        if (end_pc > scalar_last[v]) scalar_last[v] = end_pc;
    };
    auto touch_src_comp = [&](const S::Src& s, uint32_t comp, int32_t pc) {
        if (s.file == S::File::kTemp) touch_temp(s.index, comp, pc);
        else if (s.file == S::File::kOutput) touch_out(comp, pc);
    };

    struct LoopSpan { int32_t start, end; };
    LoopSpan loop_spans[32]{};
    uint32_t nloop_spans = 0u;
    int32_t  loop_open_stack[16]{};
    uint32_t loop_open_sp = 0u;

    for (size_t i = 0; i < ir.code.size(); ++i) {
        const auto& ins = ir.code[i];
        const int32_t pc = static_cast<int32_t>(i);
        if (ins.op == S::Op::kNop || ins.op == S::Op::kRet) continue;
        if (ins.op == S::Op::kLoop) {
            if (loop_open_sp < 16u) loop_open_stack[loop_open_sp++] = pc;
            continue;
        }
        if (ins.op == S::Op::kEndLoop) {
            if (loop_open_sp > 0u) {
                const int32_t ls = loop_open_stack[--loop_open_sp];
                if (nloop_spans < 32u) loop_spans[nloop_spans++] = { ls, pc };
            }
            continue;
        }
        if (ins.op == S::Op::kMov && ins.src[0].file == S::File::kInput && is_tex_input(ins.src[0].index)) {
            continue;
        }
        size_t endif_idx = 0u;
        if (is_if_kill(i, endif_idx)) {
            touch_src_comp(ins.src[0], S::swz_comp(ins.src[0].swizzle, 0), pc);
            i = endif_idx;
            continue;
        }
        if (ins.op == S::Op::kIf || ins.op == S::Op::kKill) {
            touch_src_comp(ins.src[0], S::swz_comp(ins.src[0].swizzle, 0), pc);
            continue;
        }
        if (ins.dst.file == S::File::kTemp) {
            for (uint32_t c = 0; c < 4u; ++c) {
                if ((ins.dst.mask >> c) & 1u) touch_temp(ins.dst.index, c, pc);
            }
        } else if (ins.dst.file == S::File::kOutput && ins.dst.index == 0u) {
            for (uint32_t c = 0; c < 4u; ++c) {
                if ((ins.dst.mask >> c) & 1u) touch_out(c, pc);
            }
        }
        if (ins.op == S::Op::kTex || ins.op == S::Op::kTxp || ins.op == S::Op::kTxl) {
            if (i < kMaxFragInsns && tex_is_dep[i]) {
                const uint32_t coord_dim = (ins.target == S::TexTarget::kCube) ? 3u : 2u;
                for (uint32_t cc = 0; cc < coord_dim; ++cc) {
                    touch_src_comp(ins.src[0], S::swz_comp(ins.src[0].swizzle, cc), pc);
                }
                if (ins.op == S::Op::kTxp) {
                    touch_src_comp(ins.src[0], S::swz_comp(ins.src[0].swizzle, 3), pc);
                }
            }
            continue;
        }
        if (ins.op == S::Op::kDp2 || ins.op == S::Op::kDp3 || ins.op == S::Op::kDp4) {
            const uint32_t ncomp = (ins.op == S::Op::kDp2) ? 2u : (ins.op == S::Op::kDp3 ? 3u : 4u);
            for (uint32_t k = 0; k < 2u; ++k) {
                for (uint32_t c = 0; c < ncomp; ++c) {
                    touch_src_comp(ins.src[k], S::swz_comp(ins.src[k].swizzle, c), pc);
                }
            }
            continue;
        }
        const uint32_t nsrcs = S::op_info(ins.op).srcs;
        for (uint32_t k = 0; k < nsrcs && k < 3u; ++k) {
            for (uint32_t c = 0; c < 4u; ++c) {
                if ((ins.dst.mask >> c) & 1u) {
                    touch_src_comp(ins.src[k], S::swz_comp(ins.src[k].swizzle, c), pc);
                }
            }
        }
    }
    for (uint32_t c = 0u; c < 4u; ++c) {
        if (scalar_first[kOutVirtBase + c] < 0) touch_out(c, end_pc);
    }

    // Extend any scalar live range that overlaps a loop to cover the full enclosing loop(s).
    for (uint32_t pass = 0u; pass < nloop_spans; ++pass) {
        bool changed = false;
        for (uint32_t li = 0u; li < nloop_spans; ++li) {
            const int32_t ls = loop_spans[li].start;
            const int32_t le = loop_spans[li].end;
            auto ext_v = [&](uint32_t v) {
                if (scalar_first[v] < 0) return;
                if (scalar_first[v] <= le && scalar_last[v] >= ls) {
                    if (scalar_first[v] > ls) { scalar_first[v] = ls; changed = true; }
                    if (scalar_last[v] < le)  { scalar_last[v]  = le; changed = true; }
                }
            };
            for (uint32_t v = 0u; v < ir.temps * 4u; ++v) ext_v(v);
            for (uint32_t c = 0u; c < 4u; ++c) ext_v(kOutVirtBase + c);
        }
        if (!changed) break;
    }

    // Collect active virtual scalars and sort by start PC (insertion sort, freestanding).
    uint16_t active_v[kMaxVirtScalars]{};
    uint32_t nactive = 0u;
    for (uint32_t v = 0u; v < ir.temps * 4u; ++v) {
        if (scalar_first[v] >= 0) active_v[nactive++] = static_cast<uint16_t>(v);
    }
    for (uint32_t c = 0u; c < 4u; ++c) {
        if (scalar_first[kOutVirtBase + c] >= 0) active_v[nactive++] = static_cast<uint16_t>(kOutVirtBase + c);
    }
    for (uint32_t a = 1u; a < nactive; ++a) {
        const uint16_t key = active_v[a];
        const int32_t kf = scalar_first[key];
        uint32_t b = a;
        while (b > 0u && scalar_first[active_v[b - 1u]] > kf) {
            active_v[b] = active_v[b - 1u];
            --b;
        }
        active_v[b] = key;
    }

    // Linear-scan assign physical temp registers (strict end < start avoids same-insn reuse hazards).
    uint8_t temp_reg[kMaxIrTemps][4]{};
    uint8_t out_reg[4]{};
    int32_t slot_free_after[120];
    for (uint32_t s = 0u; s < 120u; ++s) slot_free_after[s] = -1;
    const uint32_t max_temp_slots = (r_temps + (has_kill ? 1u : 0u) + 12u <= 120u)
                                        ? (120u - r_temps - (has_kill ? 1u : 0u) - 12u)
                                        : 0u;
    uint32_t used_temp_regs = 0u;
    for (uint32_t a = 0u; a < nactive; ++a) {
        const uint16_t v = active_v[a];
        const int32_t f = scalar_first[v];
        const int32_t l = scalar_last[v];
        uint32_t chosen = max_temp_slots;
        for (uint32_t s = 0u; s < max_temp_slots; ++s) {
            if (slot_free_after[s] < f) {
                chosen = s;
                break;
            }
        }
        if (chosen >= max_temp_slots) return fail(16u, r_temps + max_temp_slots);
        slot_free_after[chosen] = l;
        const uint8_t phys = static_cast<uint8_t>(r_temps + chosen);
        if (v >= kOutVirtBase) out_reg[v - kOutVirtBase] = phys;
        else temp_reg[v / 4u][v & 3u] = phys;
        if (chosen + 1u > used_temp_regs) used_temp_regs = chosen + 1u;
    }

    const uint8_t r_kill = static_cast<uint8_t>(r_temps + used_temp_regs);
    const uint8_t r_scr  = static_cast<uint8_t>(r_kill + (has_kill ? 1u : 0u));
    if (static_cast<uint32_t>(r_scr) + 12u > 120u) return fail(16u, r_scr);
    out.ntemps = 4u; // Grown dynamically by append_insn() and emit_packed_epilogue()!

    auto emit_ir = [&](UsseInsn in) -> bool {
        if (in.op != kUsseLimm && in.op != kUsseSopwm && in.repeat == 0u && in.mask == 0u) {
            in.mask = 1u;
        }
        // When dFdx/dFdy is present, helper lanes in a 2x2 quad must compute values (skipinv=0)
        // except on final output writes (matching usse_cg.c:419).
        in.skipinv = (!has_deriv || in.dst.bank == kUsseOut || in.dst.bank == kUssePa) ? 1u : 0u;
        return append_insn(out, in);
    };

    // 3. Prologue: unpack pa0 (packed vertex color) into f32 quad when not using raw F32 color_unpacked_f32.
    //    Pre-iterated texels live read-only in pa[tex_pa_base+t] and are unpacked directly at kTex sites
    //    (saves 4 temp registers and 4 redundant MOVs per pre-iterated texture!).
    if (out.uses_color && !out.color_unpacked_f32) {
        if (!emit_unpack_u8_to_f32(out, r_cin, 0u, false)) return fail(17u, 0u);
    }
    const uint8_t tex_pa_base = out.color_unpacked_f32 ? 4u : 1u;
    if (has_kill) {
        UsseInsn zk{};
        zk.op = kUsseMov;
        zk.dst = reg(kUsseTemp, r_kill);
        zk.src[1] = reg(kUsseConst, kUsseCZero);
        if (!emit_ir(zk)) return fail(17u, 99u);
    }

    // Helper: materialize one scalar component of S::Src into a UsseOperand (may emit LIMM into scr_reg).
    auto load_src_comp = [&](const S::Src& s, uint32_t c, uint8_t scr_reg, UsseOperand& opnd) -> bool {
        const uint8_t sw = S::swz_comp(s.swizzle, c);
        if (s.file == S::File::kTemp) {
            if (s.index >= kMaxIrTemps) return false;
            opnd = reg(kUsseTemp, temp_reg[s.index][sw], s.neg ? 1u : 0u, s.abs ? 1u : 0u);
            return true;
        }
        if (s.file == S::File::kInput) {
            if (out.color_unpacked_f32) {
                // kDoutiColour0 with USECOLFLOAT iterates o[4..7] into pa[0..3] in BGRA order (o[6], o[5], o[4], o[7]).
                const uint8_t pa_ch = (sw == 0u) ? 2u : (sw == 2u ? 0u : sw);
                opnd = reg(kUssePa, pa_ch, s.neg ? 1u : 0u, s.abs ? 1u : 0u);
            } else {
                opnd = reg(kUsseTemp, static_cast<uint8_t>(r_cin + sw), s.neg ? 1u : 0u, s.abs ? 1u : 0u);
            }
            return true;
        }
        if (s.file == S::File::kOutput) {
            opnd = reg(kUsseTemp, out_reg[sw], s.neg ? 1u : 0u, s.abs ? 1u : 0u);
            return true;
        }
        if (s.file == S::File::kConst) {
            opnd = reg(kUsseSa, static_cast<uint8_t>(s.index * 4u + sw), s.neg ? 1u : 0u, s.abs ? 1u : 0u);
            return true;
        }
        if (s.file == S::File::kImm && static_cast<size_t>(s.index) * 4u + sw < ir.imm.size()) {
            const uint32_t raw_bits = ir.imm[static_cast<size_t>(s.index) * 4u + sw];
            float v = 0.0f;
            __builtin_memcpy(&v, &raw_bits, sizeof(v));
            if (s.abs && v < 0.0f) v = -v;
            if (s.neg) v = -v;
            const uint32_t bits = f32_bits(v);
            if (bits == 0x00000000u) {
                opnd = reg(kUsseConst, kUsseCZero);
                return true;
            }
            if (bits == 0x3F800000u) {
                opnd = reg(kUsseConst, kUsseCOne);
                return true;
            }
            UsseInsn li{};
            li.op = kUsseLimm;
            li.dst = reg(kUsseTemp, scr_reg);
            li.imm = bits;
            if (!emit_ir(li)) return false;
            opnd = reg(kUsseTemp, scr_reg);
            return true;
        }
        return false;
    };

    auto dst_reg_comp = [&](const S::Dst& d, uint32_t c, uint8_t& out_r) -> bool {
        if (d.file == S::File::kTemp) {
            if (d.index >= kMaxIrTemps) return false;
            out_r = temp_reg[d.index][c];
            return true;
        }
        if (d.file == S::File::kOutput && d.index == 0u) {
            out_r = out_reg[c];
            return true;
        }
        return false;
    };

    auto emit_sat_clamp = [&](uint8_t reg_num) -> bool {
        UsseInsn mx{};
        mx.op = kUsseMax;
        mx.dst = reg(kUsseTemp, reg_num);
        mx.src[1] = reg(kUsseTemp, reg_num);
        mx.src[2] = reg(kUsseConst, kUsseCZero);
        if (!emit_ir(mx)) return false;
        UsseInsn mn{};
        mn.op = kUsseMin;
        mn.dst = reg(kUsseTemp, reg_num);
        mn.src[1] = reg(kUsseTemp, reg_num);
        mn.src[2] = reg(kUsseConst, kUsseCOne);
        return emit_ir(mn);
    };

    // Control-flow stacks for structured IF/ELSE/ENDIF and LOOP/BREAK/CONT/ENDLOOP.
    struct IfFrame {
        uint32_t br_false_pc = 0u;
        uint32_t br_end_pc = 0u;
        bool     has_else = false;
    };
    struct LoopFrame {
        uint32_t start_pc = 0u;
        uint32_t break_pcs[8]{};
        uint32_t nbreaks = 0u;
    };
    IfFrame   if_stack[16]{};
    uint32_t  if_sp = 0u;
    LoopFrame loop_stack[8]{};
    uint32_t  loop_sp = 0u;
    uint32_t  ret_pcs[16]{};
    uint32_t  nrets = 0u;
    bool      prev_was_br = false;

    auto emit_br = [&](uint8_t pred, int32_t offset, uint32_t& out_pc) -> bool {
        // SGX535 erratum: never place two branch instructions in the same 2-instruction pair.
        if (prev_was_br && (out.ninsns & 1u) != 0u) {
            UsseInsn nop{};
            nop.op = kUsseNop;
            if (!append_insn(out, nop)) return false;
        }
        out_pc = out.ninsns;
        UsseInsn br{};
        br.op = kUsseBr;
        br.pred = pred;
        br.offset = offset;
        prev_was_br = true;
        return append_insn(out, br);
    };
    auto patch_br = [&](uint32_t br_pc, uint8_t pred, uint32_t target_pc) -> bool {
        const int32_t off = static_cast<int32_t>(target_pc) - static_cast<int32_t>(br_pc);
        UsseInsn br{};
        br.op = kUsseBr;
        br.pred = pred;
        br.offset = off;
        uint64_t w = 0u;
        if (!usse_encode(br, w)) return false;
        out.code[br_pc] = w;
        return true;
    };

    // 4. Lower each IR instruction.
    for (size_t i = 0; i < ir.code.size(); ++i) {
        const auto& ins = ir.code[i];
        if (ins.op == S::Op::kNop) continue;
        if (ins.op == S::Op::kRet) {
            if (if_sp > 0u || loop_sp > 0u) {
                if (nrets >= 16u) return fail(34u, 0xFFu);
                uint32_t rpc = 0u;
                if (!emit_br(0u, 0, rpc)) return fail(34u, 0xFEu);
                ret_pcs[nrets++] = rpc;
            }
            continue;
        }

        // Skip pure copy-prop moves of a texcoord input into a temp (texcoord is pre-iterated by TAG).
        if (ins.op == S::Op::kMov && ins.src[0].file == S::File::kInput && is_tex_input(ins.src[0].index)) {
            continue;
        }

        // Fast-path `if (cond) { kill; } endif` (avoids branch overhead for alpha test / discard).
        size_t endif_idx = 0u;
        const bool if_kill = is_if_kill(i, endif_idx);
        if (if_kill || ins.op == S::Op::kKill) {
            prev_was_br = false;
            if (if_kill) i = endif_idx;
            if (!if_kill && ins.src[0].file == S::File::kNone) {
                UsseInsn li{};
                li.op = kUsseLimm;
                li.dst = reg(kUsseTemp, r_kill);
                li.imm = 0xFFFFFFFFu;
                if (!emit_ir(li)) return fail(18u, 1u);
            } else {
                UsseOperand kc{};
                if (!load_src_comp(ins.src[0], 0u, r_scr, kc)) return fail(18u, 2u);
                UsseInsn o{};
                o.op = kUsseOr;
                o.dst = reg(kUsseTemp, r_kill);
                o.src[1] = reg(kUsseTemp, r_kill);
                o.src[2] = kc;
                if (!emit_ir(o)) return fail(18u, 3u);
            }
            continue;
        }

        // Structured control flow: IF / ELSE / ENDIF / LOOP / BREAK / CONT / ENDLOOP.
        if (ins.op == S::Op::kIf) {
            if (if_sp >= 16u) return fail(32u, 1u);
            UsseOperand kc{};
            if (!load_src_comp(ins.src[0], 0u, r_scr, kc)) return fail(32u, 2u);
            // Flatten neg/abs if any (TEST takes no source modifiers).
            if (kc.neg || kc.abs) {
                UsseInsn mv{};
                mv.op = kUsseMov;
                mv.dst = reg(kUsseTemp, r_scr);
                mv.src[1] = kc;
                if (!emit_ir(mv)) return fail(32u, 3u);
                kc = reg(kUsseTemp, r_scr);
            }
            // Bitwise AND with itself tests == 0 (skip IF body when condition is 0).
            UsseInsn tst{};
            tst.op = kUsseTest;
            tst.mask = 1u;
            tst.skipinv = 1u;
            tst.test_type = kUsseTestTaz;
            tst.test_alu = kUsseTestAluAnd;
            tst.test_wr = 1u;
            tst.test_pdst = 0u; // p0
            tst.dst = reg(kUsseTemp, static_cast<uint8_t>(r_scr + 1u));
            tst.src[1] = kc;
            tst.src[2] = kc;
            prev_was_br = false;
            if (!append_insn(out, tst)) return fail(32u, 4u);
            uint32_t br_pc = 0u;
            if (!emit_br(1u /* p0 */, 0, br_pc)) return fail(32u, 5u);
            if_stack[if_sp++] = IfFrame{br_pc, 0u, false};
            continue;
        }
        if (ins.op == S::Op::kElse) {
            if (if_sp == 0u || if_stack[if_sp - 1u].has_else) return fail(32u, 6u);
            uint32_t br_end = 0u;
            if (!emit_br(0u, 0, br_end)) return fail(32u, 7u);
            auto& fr = if_stack[if_sp - 1u];
            if (!patch_br(fr.br_false_pc, 1u, out.ninsns)) return fail(32u, 8u);
            fr.br_end_pc = br_end;
            fr.has_else = true;
            continue;
        }
        if (ins.op == S::Op::kEndIf) {
            if (if_sp == 0u) return fail(32u, 9u);
            const auto& fr = if_stack[--if_sp];
            if (fr.has_else) {
                if (!patch_br(fr.br_end_pc, 0u, out.ninsns)) return fail(32u, 10u);
            } else {
                if (!patch_br(fr.br_false_pc, 1u, out.ninsns)) return fail(32u, 11u);
            }
            continue;
        }
        if (ins.op == S::Op::kLoop) {
            if (loop_sp >= 8u) return fail(33u, 1u);
            loop_stack[loop_sp++] = LoopFrame{out.ninsns, {}, 0u};
            continue;
        }
        if (ins.op == S::Op::kBreak) {
            if (loop_sp == 0u || loop_stack[loop_sp - 1u].nbreaks >= 8u) return fail(33u, 2u);
            uint32_t bpc = 0u;
            if (!emit_br(0u, 0, bpc)) return fail(33u, 3u);
            auto& lf = loop_stack[loop_sp - 1u];
            lf.break_pcs[lf.nbreaks++] = bpc;
            continue;
        }
        if (ins.op == S::Op::kCont) {
            if (loop_sp == 0u) return fail(33u, 4u);
            uint32_t cpc = 0u;
            if (!emit_br(0u, 0, cpc)) return fail(33u, 5u);
            if (!patch_br(cpc, 0u, loop_stack[loop_sp - 1u].start_pc)) return fail(33u, 6u);
            continue;
        }
        if (ins.op == S::Op::kEndLoop) {
            if (loop_sp == 0u) return fail(33u, 7u);
            const auto lf = loop_stack[--loop_sp];
            uint32_t bpc = 0u;
            if (!emit_br(0u, 0, bpc)) return fail(33u, 8u);
            if (!patch_br(bpc, 0u, lf.start_pc)) return fail(33u, 9u);
            for (uint32_t b = 0u; b < lf.nbreaks; ++b) {
                if (!patch_br(lf.break_pcs[b], 0u, out.ninsns)) return fail(33u, 10u);
            }
            continue;
        }

        prev_was_br = false;

        uint8_t dst_ch[4]{};
        for (uint32_t c = 0u; c < 4u; ++c) {
            if (!dst_reg_comp(ins.dst, c, dst_ch[c])) return fail(19u, static_cast<uint32_t>(ins.dst.file));
        }

        if (ins.op == S::Op::kTex || ins.op == S::Op::kTxp || ins.op == S::Op::kTxl) {
            if (i < kMaxFragInsns && tex_is_dep[i]) {
                uint32_t dslot = 0u;
                for (; dslot < ndep_tex; ++dslot) {
                    if (dep_tex_unit[dslot] == ins.unit) break;
                }
                if (dslot >= ndep_tex) return fail(20u, 0x200u | ins.unit);

                // Materialize (u, v) or (rx, ry, rz) into consecutive F32 temp registers r[r_scr..].
                const uint32_t coord_dim = (ins.target == S::TexTarget::kCube) ? 3u : 2u;
                for (uint32_t cc = 0u; cc < coord_dim; ++cc) {
                    const uint8_t dst_c = static_cast<uint8_t>(r_scr + cc);
                    UsseOperand opnd{};
                    if (!load_src_comp(ins.src[0], cc, dst_c, opnd)) return fail(20u, 0x210u | cc);
                    if (opnd.neg || opnd.abs) {
                        if (opnd.bank != kUsseTemp && opnd.bank != kUssePa) {
                            UsseInsn mv{};
                            mv.op = kUsseMov;
                            mv.dst = reg(kUsseTemp, dst_c);
                            mv.src[1] = reg(static_cast<UsseBank>(opnd.bank), opnd.num);
                            if (!emit_ir(mv)) return fail(20u, 0x220u | cc);
                            opnd.bank = kUsseTemp;
                            opnd.num = dst_c;
                        }
                        UsseInsn md{};
                        md.op = kUsseMad;
                        md.dst = reg(kUsseTemp, dst_c);
                        md.src[0] = opnd;
                        md.src[1] = reg(kUsseConst, kUsseCOne);
                        md.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(md)) return fail(20u, 0x230u | cc);
                    } else if (opnd.bank != kUsseTemp || opnd.num != dst_c) {
                        UsseInsn mv{};
                        mv.op = kUsseMov;
                        mv.dst = reg(kUsseTemp, dst_c);
                        mv.src[1] = opnd;
                        if (!emit_ir(mv)) return fail(20u, 0x240u | cc);
                    }
                }
                if (ins.op == S::Op::kTxp) {
                    const uint8_t r_w = static_cast<uint8_t>(r_scr + 3u);
                    UsseOperand wop{};
                    if (!load_src_comp(ins.src[0], 3u, r_w, wop)) return fail(20u, 0x250u);
                    if (wop.neg || wop.abs) {
                        if (wop.bank != kUsseTemp && wop.bank != kUssePa) {
                            UsseInsn mv{};
                            mv.op = kUsseMov;
                            mv.dst = reg(kUsseTemp, r_w);
                            mv.src[1] = reg(static_cast<UsseBank>(wop.bank), wop.num);
                            if (!emit_ir(mv)) return fail(20u, 0x251u);
                            wop.bank = kUsseTemp;
                            wop.num = r_w;
                        }
                        UsseInsn md{};
                        md.op = kUsseMad;
                        md.dst = reg(kUsseTemp, r_w);
                        md.src[0] = wop;
                        md.src[1] = reg(kUsseConst, kUsseCOne);
                        md.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(md)) return fail(20u, 0x252u);
                        wop = reg(kUsseTemp, r_w);
                    }
                    UsseInsn rc{};
                    rc.op = kUsseRcp;
                    rc.dst = reg(kUsseTemp, r_w);
                    rc.src[1] = wop;
                    if (!emit_ir(rc)) return fail(20u, 0x253u);
                    for (uint32_t cc = 0u; cc < coord_dim; ++cc) {
                        UsseInsn md{};
                        md.op = kUsseMad;
                        md.dst = reg(kUsseTemp, static_cast<uint8_t>(r_scr + cc));
                        md.src[0] = reg(kUsseTemp, static_cast<uint8_t>(r_scr + cc));
                        md.src[1] = reg(kUsseTemp, r_w);
                        md.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(md)) return fail(20u, 0x254u | cc);
                    }
                }

                // Issue hardware SMP2D/SMP3D (skipinv MUST be 0 so inactive 2x2 quad lanes don't stall WDF!).
                const uint8_t r_raw = static_cast<uint8_t>(r_scr + 3u);
                UsseInsn smp{};
                smp.op      = kUsseSmp;
                smp.smp_dim = static_cast<uint8_t>(coord_dim);
                smp.smp_drc = 0u;
                smp.mask    = 1u;
                smp.skipinv = 0u;
                smp.dst     = reg(kUsseTemp, r_raw);
                smp.src[0]  = reg(kUsseTemp, r_scr);
                smp.src[1]  = reg(kUsseSa, static_cast<uint8_t>(out.dep_tex_sa[dslot]));
                if (!append_insn(out, smp)) return fail(20u, 0x260u);

                UsseInsn wdf{};
                wdf.op      = kUsseWdf;
                wdf.smp_drc = 0u;
                if (!append_insn(out, wdf)) return fail(20u, 0x261u);

                // Unpack only masked channels directly from r_raw into dst_ch[c] (saves 4-5 insns per fetch).
                static constexpr uint8_t kBgraByteForCh[4] = { 2u, 1u, 0u, 3u };
                for (uint32_t c = 0; c < 4u; ++c) {
                    if (!((ins.dst.mask >> c) & 1u)) continue;
                    UsseInsn up{};
                    up.op = kUsseUnpckF32U8;
                    up.dst = reg(kUsseTemp, dst_ch[c]);
                    up.src[1] = reg(kUsseTemp, r_raw);
                    up.src[1].comp = kBgraByteForCh[c];
                    up.src[2] = up.src[1];
                    up.bytemask = 0xFu;
                    up.scale = 1u;
                    up.mask = 1u;
                    up.skipinv = has_deriv ? 0u : 1u;
                    if (!append_insn(out, up)) return fail(20u, 0x262u);
                    if (ins.dst.sat && !emit_sat_clamp(dst_ch[c])) return fail(20u, 0x263u);
                }
                continue;
            }

            uint32_t slot = 0u;
            for (; slot < ntex; ++slot) {
                if (tex_unit[slot] == ins.unit) break;
            }
            if (slot >= ntex) return fail(20u, ins.unit);
            // Unpack only masked channels directly from read-only pa[tex_pa_base + slot] (BGRA8888).
            static constexpr uint8_t kBgraByteForCh[4] = { 2u, 1u, 0u, 3u };
            const uint8_t pa_reg = static_cast<uint8_t>(tex_pa_base + slot);
            for (uint32_t c = 0; c < 4u; ++c) {
                if (!((ins.dst.mask >> c) & 1u)) continue;
                UsseInsn up{};
                up.op = kUsseUnpckF32U8;
                up.dst = reg(kUsseTemp, dst_ch[c]);
                up.src[1] = reg(kUssePa, pa_reg);
                up.src[1].comp = kBgraByteForCh[c];
                up.src[2] = up.src[1];
                up.bytemask = 0xFu;
                up.scale = 1u;
                up.mask = 1u;
                up.skipinv = has_deriv ? 0u : 1u;
                if (!append_insn(out, up)) return fail(21u, c);
            }
            continue;
        }

        if (ins.op == S::Op::kDp2 || ins.op == S::Op::kDp3 || ins.op == S::Op::kDp4) {
            const uint32_t ncomp = (ins.op == S::Op::kDp2) ? 2u : (ins.op == S::Op::kDp3 ? 3u : 4u);
            // Compute scalar dot product into r_scr+0 using FMAD chain.
            for (uint32_t c = 0; c < ncomp; ++c) {
                UsseOperand a{}, b{};
                if (!load_src_comp(ins.src[0], c, static_cast<uint8_t>(r_scr + 1u), a)) return false;
                if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(r_scr + 2u), b)) return false;
                // src0 of MAD must be TEMP or PA
                if (a.bank != kUsseTemp && a.bank != kUssePa) {
                    UsseInsn mv{};
                    mv.op = kUsseMov;
                    mv.dst = reg(kUsseTemp, static_cast<uint8_t>(r_scr + 1u));
                    mv.src[1] = reg(static_cast<UsseBank>(a.bank), a.num);
                    if (!emit_ir(mv)) return false;
                    a.bank = kUsseTemp;
                    a.num = static_cast<uint8_t>(r_scr + 1u);
                }
                UsseInsn m{};
                m.op = kUsseMad;
                m.dst = reg(kUsseTemp, r_scr);
                m.src[0] = a;
                m.src[1] = b;
                m.src[2] = (c == 0u) ? reg(kUsseConst, kUsseCZero) : reg(kUsseTemp, r_scr);
                if (!emit_ir(m)) return false;
            }
            if (ins.dst.sat && !emit_sat_clamp(r_scr)) return false;
            for (uint32_t c = 0; c < 4u; ++c) {
                if (!((ins.dst.mask >> c) & 1u)) continue;
                UsseInsn mv{};
                mv.op = kUsseMov;
                mv.dst = reg(kUsseTemp, dst_ch[c]);
                mv.src[1] = reg(kUsseTemp, r_scr);
                if (!emit_ir(mv)) return false;
            }
            continue;
        }

        // Check if component-wise writes can target dst_ch[c] directly without a cross-channel WAR hazard.
        bool direct_dst = true;
        {
            const uint32_t nsrcs = S::op_info(ins.op).srcs;
            uint8_t written_regs[4]{};
            uint32_t nwritten = 0u;
            for (uint32_t c = 0u; c < 4u && direct_dst; ++c) {
                if (!((ins.dst.mask >> c) & 1u)) continue;
                for (uint32_t k = 0u; k < nsrcs && k < 3u && direct_dst; ++k) {
                    const auto& s = ins.src[k];
                    const uint8_t sw = S::swz_comp(s.swizzle, c);
                    uint8_t sr = 0xFFu;
                    if (s.file == S::File::kTemp && s.index < kMaxIrTemps) sr = temp_reg[s.index][sw];
                    else if (s.file == S::File::kOutput) sr = out_reg[sw];
                    else continue;
                    for (uint32_t w = 0u; w < nwritten; ++w) {
                        if (written_regs[w] == sr) {
                            direct_dst = false;
                            break;
                        }
                    }
                }
                written_regs[nwritten++] = dst_ch[c];
            }
        }

        // Component-wise ops: write directly to dst_ch[c] when hazard-free, else compute via r_scr+0..3.
        // Reuse r_scr+0..3 as operand temporaries whenever direct_dst is true (saves 4 temp registers!).
        const uint8_t sb = direct_dst ? r_scr : static_cast<uint8_t>(r_scr + 4u);
        for (uint32_t c = 0; c < 4u; ++c) {
            if (!((ins.dst.mask >> c) & 1u)) continue;
            const uint8_t cdst = direct_dst ? dst_ch[c] : static_cast<uint8_t>(r_scr + c);
            UsseOperand s0{}, s1{}, s2{};

            auto ensure_s0_temp = [&](UsseOperand& opnd, uint8_t tmp_r) -> bool {
                if (opnd.bank == kUsseTemp || opnd.bank == kUssePa) return true;
                UsseInsn mv{};
                mv.op = kUsseMov;
                mv.dst = reg(kUsseTemp, tmp_r);
                mv.src[1] = reg(static_cast<UsseBank>(opnd.bank), opnd.num);
                if (!emit_ir(mv)) return false;
                opnd.bank = kUsseTemp;
                opnd.num = tmp_r;
                return true;
            };

            switch (ins.op) {
                case S::Op::kMov:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    if (s0.neg || s0.abs) {
                        if (!ensure_s0_temp(s0, sb)) return false;
                        UsseInsn m{};
                        m.op = kUsseMad;
                        m.dst = reg(kUsseTemp, cdst);
                        m.src[0] = s0;
                        m.src[1] = reg(kUsseConst, kUsseCOne);
                        m.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(m)) return false;
                    } else if (!(s0.bank == kUsseTemp && s0.num == cdst)) {
                        UsseInsn mv{};
                        mv.op = kUsseMov;
                        mv.dst = reg(kUsseTemp, cdst);
                        mv.src[1] = s0;
                        if (!emit_ir(mv)) return false;
                    }
                    break;

                case S::Op::kAdd:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return false;
                    if (!ensure_s0_temp(s0, sb)) return false;
                    {
                        UsseInsn m{};
                        m.op = kUsseMad;
                        m.dst = reg(kUsseTemp, cdst);
                        m.src[0] = s0;
                        m.src[1] = reg(kUsseConst, kUsseCOne);
                        m.src[2] = s1;
                        if (!emit_ir(m)) return false;
                    }
                    break;

                case S::Op::kMul:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return false;
                    if (!ensure_s0_temp(s0, sb)) return false;
                    {
                        UsseInsn m{};
                        m.op = kUsseMad;
                        m.dst = reg(kUsseTemp, cdst);
                        m.src[0] = s0;
                        m.src[1] = s1;
                        m.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(m)) return false;
                    }
                    break;

                case S::Op::kMad:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return false;
                    if (!load_src_comp(ins.src[2], c, static_cast<uint8_t>(sb + 2u), s2)) return false;
                    if (!ensure_s0_temp(s0, sb)) return false;
                    {
                        UsseInsn m{};
                        m.op = kUsseMad;
                        m.dst = reg(kUsseTemp, cdst);
                        m.src[0] = s0;
                        m.src[1] = s1;
                        m.src[2] = s2;
                        if (!emit_ir(m)) return false;
                    }
                    break;

                case S::Op::kMin:
                case S::Op::kMax:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return false;
                    {
                        UsseInsn m{};
                        m.op = (ins.op == S::Op::kMin) ? kUsseMin : kUsseMax;
                        m.dst = reg(kUsseTemp, cdst);
                        m.src[1] = s0;
                        m.src[2] = s1;
                        if (!emit_ir(m)) return false;
                    }
                    break;

                case S::Op::kRcp:
                case S::Op::kRsq:
                case S::Op::kExp2:
                case S::Op::kLog2:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    {
                        UsseInsn m{};
                        m.op = (ins.op == S::Op::kRcp)  ? kUsseRcp :
                               (ins.op == S::Op::kRsq)  ? kUsseRsq :
                               (ins.op == S::Op::kExp2) ? kUsseExp : kUsseLog;
                        m.dst = reg(kUsseTemp, cdst);
                        m.src[1] = s0;
                        if (!emit_ir(m)) return false;
                    }
                    break;

                case S::Op::kSqrt:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    {
                        UsseInsn rs{};
                        rs.op = kUsseRsq;
                        rs.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        rs.src[1] = s0;
                        if (!emit_ir(rs)) return false;
                        UsseInsn rc{};
                        rc.op = kUsseRcp;
                        rc.dst = reg(kUsseTemp, cdst);
                        rc.src[1] = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        if (!emit_ir(rc)) return false;
                    }
                    break;

                case S::Op::kFract:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return false;
                    {
                        UsseInsn sf{};
                        sf.op = kUsseSubFlr;
                        sf.dst = reg(kUsseTemp, cdst);
                        sf.src[1] = s0;
                        sf.src[2] = s0;
                        if (!emit_ir(sf)) return false;
                    }
                    break;

                case S::Op::kFloor:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(22u, 1u);
                    {
                        UsseInsn sf{};
                        sf.op = kUsseSubFlr;
                        sf.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        sf.src[1] = s0;
                        sf.src[2] = s0;
                        if (!emit_ir(sf)) return fail(22u, 2u);
                        if (!ensure_s0_temp(s0, sb)) return fail(22u, 3u);
                        UsseInsn sub{};
                        sub.op = kUsseMad;
                        sub.dst = reg(kUsseTemp, cdst);
                        sub.src[0] = s0;
                        sub.src[1] = reg(kUsseConst, kUsseCOne);
                        sub.src[2] = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u), 1u, 0u);
                        if (!emit_ir(sub)) return fail(22u, 4u);
                    }
                    break;

                case S::Op::kCeil:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(22u, 5u);
                    {
                        // ceil(x) = -floor(-x) = x + fract(-x)
                        UsseOperand neg_s0 = s0;
                        neg_s0.neg = neg_s0.neg ? 0u : 1u;
                        UsseInsn sf{};
                        sf.op = kUsseSubFlr;
                        sf.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        sf.src[1] = neg_s0;
                        sf.src[2] = neg_s0;
                        if (!emit_ir(sf)) return fail(22u, 6u);
                        if (!ensure_s0_temp(s0, sb)) return fail(22u, 7u);
                        UsseInsn add{};
                        add.op = kUsseMad;
                        add.dst = reg(kUsseTemp, cdst);
                        add.src[0] = s0;
                        add.src[1] = reg(kUsseConst, kUsseCOne);
                        add.src[2] = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        if (!emit_ir(add)) return fail(22u, 8u);
                    }
                    break;

                case S::Op::kPow:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(22u, 9u);
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return fail(22u, 10u);
                    {
                        UsseInsn lg{};
                        lg.op = kUsseLog;
                        lg.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        lg.src[1] = s0;
                        if (!emit_ir(lg)) return fail(22u, 11u);
                        UsseInsn ml{};
                        ml.op = kUsseMad;
                        ml.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        ml.src[0] = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        ml.src[1] = s1;
                        ml.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(ml)) return fail(22u, 12u);
                        UsseInsn ex{};
                        ex.op = kUsseExp;
                        ex.dst = reg(kUsseTemp, cdst);
                        ex.src[1] = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        if (!emit_ir(ex)) return fail(22u, 13u);
                    }
                    break;

                case S::Op::kSign:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(22u, 14u);
                    {
                        if (!ensure_s0_temp(s0, sb)) return fail(22u, 15u);
                        UsseInsn mc1{};
                        mc1.op = kUsseMovc;
                        mc1.movc_type = 0u; // F32
                        mc1.movc_test = kUsseMovcTnz;
                        mc1.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        mc1.src[0] = s0;
                        mc1.src[1] = reg(kUsseConst, kUsseCOne);
                        mc1.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(mc1)) return fail(22u, 16u);
                        UsseInsn neg1{};
                        neg1.op = kUsseLimm;
                        neg1.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        neg1.imm = 0xBF800000u; // -1.0f
                        if (!emit_ir(neg1)) return fail(22u, 17u);
                        UsseInsn mc2{};
                        mc2.op = kUsseMovc;
                        mc2.movc_type = 0u; // F32
                        mc2.movc_test = kUsseMovcTn;
                        mc2.dst = reg(kUsseTemp, cdst);
                        mc2.src[0] = s0;
                        mc2.src[1] = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        mc2.src[2] = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        if (!emit_ir(mc2)) return fail(22u, 18u);
                    }
                    break;

                case S::Op::kDdx:
                case S::Op::kDdy:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(22u, 19u);
                    if (!ensure_s0_temp(s0, sb)) return fail(22u, 20u);
                    {
                        UsseInsn d{};
                        d.op = (ins.op == S::Op::kDdx) ? kUsseDsx : kUsseDsy;
                        d.dst = reg(kUsseTemp, cdst);
                        d.src[1] = s0;
                        d.src[2] = s0;
                        if (!emit_ir(d)) return fail(22u, 21u);
                    }
                    break;

                case S::Op::kDiv:
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(23u, 1u);
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return fail(23u, 2u);
                    {
                        UsseInsn rc{};
                        rc.op = kUsseRcp;
                        rc.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        rc.src[1] = s1;
                        if (!emit_ir(rc)) return fail(23u, 3u);
                        if (!ensure_s0_temp(s0, sb)) return fail(23u, 4u);
                        UsseInsn m{};
                        m.op = kUsseMad;
                        m.dst = reg(kUsseTemp, cdst);
                        m.src[0] = s0;
                        m.src[1] = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        m.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(m)) return fail(23u, 5u);
                    }
                    break;

                case S::Op::kSlt:
                case S::Op::kSle:
                case S::Op::kSge:
                case S::Op::kSgt:
                case S::Op::kSeq:
                case S::Op::kSne: {
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(24u, 1u);
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return fail(24u, 2u);
                    const bool swap_ab = (ins.op == S::Op::kSgt || ins.op == S::Op::kSle);
                    UsseOperand lhs = swap_ab ? s1 : s0;
                    UsseOperand rhs = swap_ab ? s0 : s1;
                    if (!ensure_s0_temp(lhs, sb)) return fail(24u, 3u);
                    rhs.neg = rhs.neg ? 0u : 1u;
                    UsseInsn diff{};
                    diff.op = kUsseMad;
                    diff.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                    diff.src[0] = lhs;
                    diff.src[1] = reg(kUsseConst, kUsseCOne);
                    diff.src[2] = rhs;
                    if (!emit_ir(diff)) return fail(24u, 4u);

                    UsseInsn all1{};
                    all1.op = kUsseLimm;
                    all1.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 3u));
                    all1.imm = 0xFFFFFFFFu;
                    if (!emit_ir(all1)) return fail(24u, 5u);

                    UsseInsn mc{};
                    mc.op = kUsseMovc;
                    mc.movc_type = 0u; // F32
                    mc.movc_test = (ins.op == S::Op::kSlt || ins.op == S::Op::kSgt) ? kUsseMovcTn :
                                   (ins.op == S::Op::kSge || ins.op == S::Op::kSle) ? kUsseMovcTpz :
                                   (ins.op == S::Op::kSeq) ? kUsseMovcTz : kUsseMovcTnz;
                    mc.dst = reg(kUsseTemp, cdst);
                    mc.src[0] = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                    mc.src[1] = reg(kUsseTemp, static_cast<uint8_t>(sb + 3u));
                    mc.src[2] = reg(kUsseConst, kUsseCZero);
                    if (!emit_ir(mc)) return fail(24u, 6u);
                    break;
                }

                case S::Op::kSel: {
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(25u, 1u);
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return fail(25u, 2u);
                    if (!load_src_comp(ins.src[2], c, static_cast<uint8_t>(sb + 2u), s2)) return fail(25u, 3u);
                    if (!ensure_s0_temp(s0, sb)) return fail(25u, 4u);
                    if (s1.neg || s1.abs) {
                        if (!ensure_s0_temp(s1, static_cast<uint8_t>(sb + 1u))) return fail(25u, 5u);
                        UsseInsn m{};
                        m.op = kUsseMad;
                        m.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                        m.src[0] = s1;
                        m.src[1] = reg(kUsseConst, kUsseCOne);
                        m.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(m)) return fail(25u, 6u);
                        s1 = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                    }
                    if (s2.neg || s2.abs) {
                        if (!ensure_s0_temp(s2, static_cast<uint8_t>(sb + 2u))) return fail(25u, 7u);
                        UsseInsn m{};
                        m.op = kUsseMad;
                        m.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                        m.src[0] = s2;
                        m.src[1] = reg(kUsseConst, kUsseCOne);
                        m.src[2] = reg(kUsseConst, kUsseCZero);
                        if (!emit_ir(m)) return fail(25u, 8u);
                        s2 = reg(kUsseTemp, static_cast<uint8_t>(sb + 2u));
                    }
                    UsseInsn mc{};
                    mc.op = kUsseMovc;
                    mc.movc_type = 3u; // I32
                    mc.movc_test = kUsseMovcTnz;
                    mc.dst = reg(kUsseTemp, cdst);
                    mc.src[0] = s0;
                    mc.src[1] = s1;
                    mc.src[2] = s2;
                    if (!emit_ir(mc)) return fail(25u, 9u);
                    break;
                }

                case S::Op::kNot: {
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(26u, 1u);
                    UsseInsn all1{};
                    all1.op = kUsseLimm;
                    all1.dst = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                    all1.imm = 0xFFFFFFFFu;
                    if (!emit_ir(all1)) return fail(26u, 2u);
                    UsseInsn x{};
                    x.op = kUsseXor;
                    x.dst = reg(kUsseTemp, cdst);
                    x.src[1] = s0;
                    x.src[2] = reg(kUsseTemp, static_cast<uint8_t>(sb + 1u));
                    if (!emit_ir(x)) return fail(26u, 3u);
                    break;
                }

                case S::Op::kAnd:
                case S::Op::kOr:
                case S::Op::kXor: {
                    if (!load_src_comp(ins.src[0], c, sb, s0)) return fail(27u, 1u);
                    if (!load_src_comp(ins.src[1], c, static_cast<uint8_t>(sb + 1u), s1)) return fail(27u, 2u);
                    UsseInsn bw{};
                    bw.op = (ins.op == S::Op::kAnd) ? kUsseAnd :
                            (ins.op == S::Op::kOr)  ? kUsseOr : kUsseXor;
                    bw.dst = reg(kUsseTemp, cdst);
                    bw.src[1] = s0;
                    bw.src[2] = s1;
                    if (!emit_ir(bw)) return fail(27u, 3u);
                    break;
                }

                default:
                    return fail(28u, static_cast<uint32_t>(ins.op));
            }
            if (ins.dst.sat && !emit_sat_clamp(cdst)) return fail(29u, c);
        }

        // Write back scratch results to destination channels when scratch was required.
        if (!direct_dst) {
            for (uint32_t c = 0; c < 4u; ++c) {
                if (!((ins.dst.mask >> c) & 1u)) continue;
                UsseInsn mv{};
                mv.op = kUsseMov;
                mv.dst = reg(kUsseTemp, dst_ch[c]);
                mv.src[1] = reg(kUsseTemp, static_cast<uint8_t>(r_scr + c));
                if (!emit_ir(mv)) return fail(30u, c);
            }
        }
    }

    if (if_sp != 0u || loop_sp != 0u) return fail(34u, if_sp | (loop_sp << 8));

    // Patch any early returns to jump straight to the epilogue.
    for (uint32_t r = 0u; r < nrets; ++r) {
        if (!patch_br(ret_pcs[r], 0u, out.ninsns)) return fail(34u, 0xFDu);
    }

    // 5. Epilogue: pack out_reg[0..3] directly into o0 when opaque, or into r_scr then blend/kill into o0.
    if (!has_kill && !blend.enable && blend.mask == 0xFu) {
        if (!emit_pack_f32_to_u8(out, kUsseOut, 0u, out_reg, dst_rgba, true)) return fail(31u, 1u);
    } else {
        if (!emit_pack_f32_to_u8(out, kUsseTemp, r_scr, out_reg, dst_rgba, false)) return fail(31u, 1u);
        if (!has_kill) {
            if (!emit_packed_epilogue(out, kUsseTemp, r_scr, blend, blend_const, static_cast<uint8_t>(r_scr + 1u))) {
                return fail(31u, 2u);
            }
        } else if (!blend.enable && blend.mask == 0xFu) {
            UsseInsn mc{};
            mc.op = kUsseMovc;
            mc.movc_type = 3u; // I32
            mc.movc_test = kUsseMovcTnz;
            mc.dst = reg(kUsseOut, 0u);
            mc.src[0] = reg(kUsseTemp, r_kill);
            mc.src[1] = reg(kUsseOut, 0u);
            mc.src[2] = reg(kUsseTemp, r_scr);
            mc.mask = 1u;
            mc.skipinv = 1u;
            mc.end = 1u;
            if (!append_insn(out, mc)) return fail(31u, 3u);
        } else {
            const uint8_t r_orig = static_cast<uint8_t>(r_scr + 1u);
            UsseInsn sv{};
            sv.op = kUsseMov;
            sv.dst = reg(kUsseTemp, r_orig);
            sv.src[1] = reg(kUsseOut, 0u);
            if (!emit_ir(sv)) return fail(31u, 4u);
            if (!emit_packed_epilogue(out, kUsseTemp, r_scr, blend, blend_const, static_cast<uint8_t>(r_scr + 2u))) {
                return fail(31u, 5u);
            }
            // Clear .end from the blend's last instruction so the kill select terminates the shader.
            if (out.ninsns == 0u) return fail(31u, 6u);
            out.code[out.ninsns - 1u] &= ~(uint64_t{1} << (32u + 18u));
            UsseInsn mc{};
            mc.op = kUsseMovc;
            mc.movc_type = 3u; // I32
            mc.movc_test = kUsseMovcTnz;
            mc.dst = reg(kUsseOut, 0u);
            mc.src[0] = reg(kUsseTemp, r_kill);
            mc.src[1] = reg(kUsseTemp, r_orig);
            mc.src[2] = reg(kUsseOut, 0u);
            mc.mask = 1u;
            mc.skipinv = 1u;
            mc.end = 1u;
            if (!append_insn(out, mc)) return fail(31u, 7u);
        }
    }
    out.ntemps = (out.ntemps + 3u) & ~3u;
    if (out.ntemps < 4u) out.ntemps = 4u;
    return usse_program_has_end(out.code, out.ninsns);
}

} // namespace pvr::sgx
