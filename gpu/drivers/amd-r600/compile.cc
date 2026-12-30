// AMD R600/R700 (TeraScale 1): compiler of vendor-neutral shader IR vertex, geometry and fragment shaders to VLIW5
// programs
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "compile.h"

namespace fb::r600 {

namespace S = gpu::shader;

uint8_t spi_semantic(S::Sem sem, uint8_t index) {
    switch (sem) {
    case S::Sem::kGeneric: // line_gs() varyings of 0xfe and 0xfd on otherwise unused semantics
        return index < 63 ? static_cast<uint8_t>(1 + index) : index >= 0xfd && index <= 0xfe ? static_cast<uint8_t>(index - 0x80) : 0;
    case S::Sem::kColor: return index < 2 ? static_cast<uint8_t>(0x40 + index) : 0;
    case S::Sem::kBackColor: return index < 2 ? static_cast<uint8_t>(0x42 + index) : 0;
    case S::Sem::kTexCoord: return index < 16 ? static_cast<uint8_t>(0x50 + index) : 0;
    case S::Sem::kFog: return 0x60;
    case S::Sem::kClipDist: return index < 2 ? static_cast<uint8_t>(0x61 + index) : 0;
    case S::Sem::kPrimitiveId: return 0x63; // written by a geometry shader
    default: return 0;
    }
}

namespace {

// GS R0.xyw, R1.xyz: ESGS ring dword offsets of the vertices (UNVERIFIED: Mesa sfn_shader_gs.cpp:133)
constexpr uint8_t kGsVtx[6][2] = {{0, 0}, {0, 1}, {0, 3}, {1, 0}, {1, 1}, {1, 2}};
constexpr uint32_t kGsInputGprs = 24; // most GPRs of GS inputs kept for all vertices

using S::File;
using S::Op;
using S::Sem;
using S::TexTarget;
using isa::Src;

struct R {
    uint32_t gpr = 0, chan = 0;
};
inline Src rs(R r) { return isa::gpr(r.gpr, r.chan); }

inline uint32_t fbits(float f) {
    uint32_t u;
    __builtin_memcpy(&u, &f, 4);
    return u;
}

// Inline constants where the hardware has them, else a literal
inline Src imm(uint32_t v) {
    switch (v) {
    case 0: return isa::zero();
    case 0x3f800000: return isa::one();
    case 0x3f000000: return isa::half();
    case 1: return Src{isa::kSrc1Int, 0, false, false, 0};
    case 0xffffffff: return Src{isa::kSrcM1Int, 0, false, false, 0};
    default: return isa::lit(v);
    }
}
inline Src immf(float f) { return imm(fbits(f)); }
inline uint32_t fold(uint32_t v, bool abs, bool neg) { return (abs ? v & 0x7fffffffu : v) ^ (neg ? 0x80000000u : 0u); }

constexpr float kInv2Pi = 0.15915494309189535f, k2Pi = 6.283185307179586f, kPi = 3.141592653589793f;

bool shadow(TexTarget t) {
    return t == TexTarget::kShadow1D || t == TexTarget::kShadow2D || t == TexTarget::kShadowCube ||
           t == TexTarget::kShadow2DArray || t == TexTarget::kShadowRect || t == TexTarget::kShadow1DArray;
}
bool layered(TexTarget t) {
    return t == TexTarget::k1DArray || t == TexTarget::k2DArray || t == TexTarget::kShadow2DArray ||
           t == TexTarget::kShadow1DArray || t == TexTarget::k2DMSArray;
}
bool cube(TexTarget t) { return t == TexTarget::kCube || t == TexTarget::kShadowCube; }
bool rect(TexTarget t) { return t == TexTarget::kRect || t == TexTarget::kShadowRect; }
uint32_t coords(TexTarget t) {
    switch (t) {
    case TexTarget::k1D: case TexTarget::k1DArray: case TexTarget::kShadow1D: case TexTarget::kShadow1DArray: return 1;
    case TexTarget::k3D: case TexTarget::kCube: case TexTarget::kShadowCube: return 3;
    default: return 2;
    }
}

struct Flow {
    bool loop = false, wrap = false, ret = false;
    uint32_t a = 0, b = ~0u; // if: JUMP, ELSE; loop: LOOP_START
    uint32_t pushes = 0;     // loop: pushes outside of it
};
struct Pending {
    uint32_t at, level; // LOOP_BREAK / LOOP_CONTINUE to the LOOP_END of flow_[level]
};
struct Export {
    isa::Export type;
    uint32_t base, gpr;
    uint8_t sel[4];
};

class Compiler {
public:
    Compiler(const S::Module& m, const CompileOptions& o, isa::Program& p, ShaderInfo& info)
        : m_(m), o_(o), p_(p), info_(info), vs_(m.stage == S::Stage::kVertex), gs_(m.stage == S::Stage::kGeometry),
          cs_(m.stage == S::Stage::kCompute), es_(vs_ && o.es) {}

    const char* run() {
        if (const char* e = scan()) return e;
        if (const char* e = layout()) return e;
        if (const char* e = prologue()) return e;
        if (wrap_) open_loop(true);
        for (uint32_t i = 0; i < m_.code.size() && !err_; ++i) {
            if (i + 1 == m_.code.size() && m_.code[i].op == Op::kRet && !wrap_) break;
            in_ = &m_.code[i];
            scratch_top_ = scratch_base_;
            if (in_->op == Op::kIf && i + 2 < m_.code.size() && m_.code[i + 2].op == Op::kEndIf &&
                (m_.code[i + 1].op == Op::kBreak || m_.code[i + 1].op == Op::kCont)) {
                // if (c) break: the lanes with c leave by the predicate of an ALU_BREAK / ALU_CONTINUE clause
                for (uint32_t k = 0; k < 3; ++k) pre_[k] = -1;
                if (fetched(in_->src[0]) && !preload(0)) return err_;
                if (const char* e = leave(m_.code[i + 1].op, raw(0, 0))) return e;
                i += 2;
                continue;
            }
            if (const char* e = inst(*in_)) return e;
        }
        if (err_) return err_;
        if (!flow_.empty() && wrap_) {
            add_break(p_.cf(isa::kCfLoopBreak), 0);
            close_loop();
        }
        if (!flow_.empty()) return "unbalanced control flow";
        if (const char* e = exports()) return e;
        if (p_.gprs() > o_.max_gprs) return "too many registers";
        if (!p_.finish()) return p_.error() ? "instruction packing failed" : "out of memory";
        info_.gprs = p_.gprs();
        if (info_.inputs.failed() || info_.params.failed() || info_.consts.failed() ||
            info_.pushes_at_loop_depth.failed() || flow_.failed() || pending_.failed() || exports_.failed() ||
            in_gpr_.failed() || gs_pv_.failed())
            return "out of memory";
        return nullptr;
    }

private:
    const S::Module& m_;
    const CompileOptions& o_;
    isa::Program& p_;
    ShaderInfo& info_;
    const bool vs_, gs_, cs_, es_;
    const char* err_ = nullptr;
    uint32_t nv_ = 0, ebase_ = 0; // GS: vertices of an input primitive, GPR of the export base (vec4s, .x)
    gpu::Vec<uint8_t> gs_pv_;     // GS: input i holds nv_ GPRs, one per vertex
    gpu::Vec<uint8_t> gs_slot_;   // GS: ESGS ring vec4 of input i
    bool gs_lazy_ = false;        // GS: inputs fetched where read, the vertex offsets at voff_ .x
    uint32_t voff_ = 0;
    const S::Inst* in_ = nullptr;
    gpu::Vec<uint8_t> in_gpr_;
    uint32_t temp_base_ = 0, out_base_ = 0, flag_ = 0, pid_ = 0, edge_ = 0, scratch_base_ = 0, scratch_top_ = 0;
    int32_t pre_[3] = {-1, -1, -1};
    bool wrap_ = false, flag_used_ = false;
    gpu::Vec<Flow> flow_;
    gpu::Vec<Pending> pending_;
    gpu::Vec<Export> exports_;
    uint32_t pushes_ = 0, loops_ = 0;
    int32_t face_slot_ = -1;
    gpu::Vec<uint8_t> back_; // FS two-sided: slot of the back color of each input

    // ------------------------------------------------------------------ module checks and register layout

    const char* scan() {
        if (m_.stage != S::Stage::kVertex && m_.stage != S::Stage::kFragment && !gs_ && !cs_)
            return "only vertex, geometry, fragment and compute shaders";
        if (gs_ && m_.gs_invocations > 1) return "geometry shader invocations are lowered before";
        if (es_ && o_.nso) return "stream output of an ES";
        if (!cs_ && (m_.sbufs.size() || m_.images.size() || m_.shared_bytes)) return "memory and images are not supported";
        if (cs_) {
            if (m_.images.size() || m_.shared_bytes) return "shared memory and images are not supported";
            for (const S::StorageBuf& sb : m_.sbufs)
                if (sb.binding >= kMaxComputeSbufs) return "storage buffer binding out of range";
        }
        uint32_t depth = 0, loops = 0;
        for (uint32_t i = 0; i < m_.code.size(); ++i) {
            const S::Inst& in = m_.code[i];
            const S::OpClass cls = S::op_info(in.op).cls;
            if (cls == S::OpClass::kD) return "doubles are not supported";
            if (cls == S::OpClass::kMem) {
                if (cs_ && (in.op == Op::kLdG || in.op == Op::kStG)) {
                    if (in.unit >= kMaxComputeSbufs) return "storage buffer binding out of range";
                    if (in.op == Op::kLdG) info_.sbuf_reads |= 1u << in.unit;
                    else info_.sbuf_writes |= 1u << in.unit;
                    continue;
                }
                return "memory and images are not supported";
            }
            switch (in.op) {
            case Op::kTg4: case Op::kLodq: return "TG4 and LODQ are lowered before (lower_gather_lodq)";
            case Op::kBarrier: return cs_ ? "workgroup barriers are not supported on R600/R700" : "not a VS, GS or FS op";
            case Op::kMemBar:
                if (!cs_) return "not a VS, GS or FS op";
                break;
            case Op::kEmit: case Op::kEndPrim:
                if (!gs_) return "Emit or EndPrim outside of a geometry shader";
                if (in.unit) return "vertex streams other than 0";
                break;
            case Op::kInterpC: case Op::kInterpS: case Op::kInterpO: return "interpolation ops are not supported";
            case Op::kVoteAny: return "VoteAny is not supported";
            case Op::kOrder: case Op::kDemote: return "Order and Demote are not supported";
            case Op::kIf: ++depth; break;
            case Op::kEndIf: --depth; break;
            case Op::kLoop: ++depth, ++loops; break;
            case Op::kEndLoop: --depth, --loops; break;
            case Op::kRet:
                if (depth || i + 1 != m_.code.size()) wrap_ = true;
                if (loops) flag_used_ = true;
                break;
            case Op::kKill:
                if (m_.stage != S::Stage::kFragment) return "Kill outside of a fragment shader";
                if (loops) wrap_ = flag_used_ = true; // a killed pixel leaves the loops like a Ret
                info_.kills = true;
                break;
            default: break;
            }
        }
        return nullptr;
    }

    const char* layout() {
        if (!in_gpr_.resize(m_.inputs.size())) return "out of memory";
        uint32_t next = (vs_ || cs_) ? 1u : 0u; // VS/CS R0: vertex (invocation) and instance id
        if (cs_) {
            for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
                const S::Io& io = m_.inputs[i];
                switch (io.sem) {
                case Sem::kLocalId: case Sem::kGroupId: case Sem::kGlobalId: case Sem::kNumGroups:
                case Sem::kLocalIndex:
                    info_.cs_has_ids = true;
                    break;
                default: return "unsupported compute shader input";
                }
                in_gpr_[i] = static_cast<uint8_t>(next++);
            }
        } else if (gs_) {
            // R0.xyw, R1.xyz: ESGS ring dword offsets of the vertices, R0.z the primitive id (UNVERIFIED: Mesa
            // sfn_shader_gs.cpp:133)
            nv_ = S::gs_prim_vertices(m_.gs_in), next = 2;
            if (!gs_pv_.resize(m_.inputs.size()) || !gs_slot_.resize(m_.inputs.size())) return "out of memory";
            uint32_t slots = 0;
            for (const S::Io& io : m_.inputs) slots += io.sem != Sem::kPrimitiveId && io.sem != Sem::kInvocationId;
            // all vertices in GPRs would crowd out the other stages of the shared register file
            gs_lazy_ = slots * nv_ > kGsInputGprs;
            slots = 0;
            for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
                const S::Io& io = m_.inputs[i];
                in_gpr_[i] = static_cast<uint8_t>(next);
                if (io.sem == Sem::kPrimitiveId || io.sem == Sem::kInvocationId) { // 0 of the only invocation
                    ++next, info_.gs_prim_id |= io.sem == Sem::kPrimitiveId;
                    continue;
                }
                gs_pv_[i] = 1, gs_slot_[i] = static_cast<uint8_t>(slots++);
                if (!gs_lazy_) next += nv_;
            }
            if (gs_lazy_) voff_ = next, next += nv_;
        } else if (vs_) {
            for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
                const S::Io& io = m_.inputs[i];
                if (io.sem == Sem::kVertexId) info_.vertex_id = true;
                else if (io.sem == Sem::kInstanceId) info_.instance_id = true;
                else if (io.sem != Sem::kGeneric) return "unsupported vertex shader input";
                else if (io.index >= o_.nattrs || !o_.attrs[io.index].used) return "vertex attribute without layout";
                in_gpr_[i] = static_cast<uint8_t>(next++);
            }
        } else {
            for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
                const S::Io& io = m_.inputs[i];
                if (io.sample) return "per sample inputs are not supported";
                PsInput pi;
                pi.flat = io.interp == S::Interp::kFlat;
                pi.linear = io.interp == S::Interp::kNoPerspective;
                pi.centroid = io.centroid;
                switch (io.sem) {
                case Sem::kFragCoord:
                    pi.kind = PsSlot::kPosition;
                    info_.position_gpr = static_cast<int32_t>(info_.inputs.size());
                    break;
                case Sem::kFrontFace:
                    pi.kind = PsSlot::kFace;
                    face_slot_ = info_.face_gpr = static_cast<int32_t>(info_.inputs.size());
                    break;
                case Sem::kPointCoord: pi.sprite = true; break;
                case Sem::kPrimitiveId: pi.semantic = spi_semantic(io.sem, 0), pi.flat = true; break;
                case Sem::kGeneric: case Sem::kColor: case Sem::kBackColor: case Sem::kTexCoord: case Sem::kFog:
                case Sem::kClipDist:
                    pi.semantic = spi_semantic(io.sem, io.index);
                    if (!pi.semantic) return "fragment shader input index out of range";
                    break;
                default: return "unsupported fragment shader input";
                }
                in_gpr_[i] = static_cast<uint8_t>(info_.inputs.size());
                info_.inputs.push(pi);
            }
            if (o_.two_side && !back_.resize(m_.inputs.size())) return "out of memory";
            if (o_.two_side)
                for (uint32_t i = 0; i < m_.inputs.size(); ++i)
                    if (m_.inputs[i].sem == Sem::kColor) {
                        PsInput pi = info_.inputs[in_gpr_[i]];
                        pi.semantic = spi_semantic(Sem::kBackColor, m_.inputs[i].index);
                        back_[i] = static_cast<uint8_t>(info_.inputs.size());
                        info_.inputs.push(pi);
                        if (face_slot_ < 0) {
                            PsInput f;
                            f.kind = PsSlot::kFace;
                            face_slot_ = info_.face_gpr = static_cast<int32_t>(info_.inputs.size());
                            info_.inputs.push(f);
                        }
                    }
            next = static_cast<uint32_t>(info_.inputs.size());
        }
        temp_base_ = next;
        out_base_ = temp_base_ + m_.temps;
        flag_ = out_base_ + static_cast<uint32_t>(m_.outputs.size());
        ebase_ = flag_ + (flag_used_ ? 1u : 0u);
        pid_ = ebase_ + (gs_ ? 1u : 0u);
        edge_ = pid_ + (vs_ && o_.prim_id ? 1u : 0u);
        scratch_base_ = scratch_top_ = edge_ + (vs_ && o_.edge_resource && !o_.copy_shader ? 1u : 0u);
        if (scratch_base_ > o_.max_gprs) return "too many registers";
        for (const S::ConstBuf& c : m_.cbufs) {
            ConstPlace cp;
            cp.binding = c.binding, cp.bank = static_cast<uint8_t>(info_.consts.size());
            cp.vec4s = static_cast<uint16_t>(c.vec4s);
            if (c.vec4s > isa::kKcacheConsts) return "too many constant vec4s";
            info_.consts.push(cp);
        }
        info_.driver_bank = static_cast<uint32_t>(info_.consts.size());
        info_.cs_row = 0;
        info_.buffer_row = cs_ ? (info_.cs_has_ids ? kComputeRows : 0u)
                               : (!vs_ && o_.frag_rows && info_.position_gpr >= 0 ? 1u : 0u);
        uint32_t units = 0;
        for (const S::Sampler& s : m_.samplers)
            if (s.target == TexTarget::kBuffer && s.unit < 32) info_.tex_buffers |= 1u << s.unit, units = s.unit + 1u;
        info_.driver_vec4s = info_.buffer_row + units * kBufferRows;
        if (info_.driver_bank + (info_.driver_vec4s ? 1u : 0u) > isa::kKcacheBanks) return "too many constant buffers";
        for (const S::Inst& in : m_.code) // relative reads of a buffer go through a VTX fetch
            for (uint32_t k = 0; k < 3; ++k)
                if (in.src[k].file == File::kConst && in.src[k].rel != S::kNoRel)
                    for (ConstPlace& cp : info_.consts) cp.rel |= cp.binding == in.src[k].buf;
        for (const S::Sampler& s : m_.samplers)
            if (s.unit < 32) info_.samplers |= 1u << s.unit;
        if (gs_) {
            // without outputs (primitives counted only) a vertex still takes a GSVS ring vec4
            info_.gs_vert_vec4s = m_.outputs.empty() ? 1u : static_cast<uint32_t>(m_.outputs.size());
            info_.gs_max_vertices = m_.gs_max_vertices;
        }
        for (const S::Io& io : m_.outputs) {
            if (es_ || cs_) continue; // only the ring slots the geometry shader reads matter; CS has no outputs
            if (vs_ || gs_) {
                switch (io.sem) {
                case Sem::kPosition: break;
                case Sem::kPointSize: info_.point_size = true; break;
                case Sem::kClipDist:
                    if (io.index > 1) return "clip distance index out of range";
                    if (io.index + 1u > info_.clip_vecs) info_.clip_vecs = static_cast<uint8_t>(io.index + 1);
                    break;
                case Sem::kGeneric: case Sem::kColor: case Sem::kBackColor: case Sem::kTexCoord: case Sem::kFog:
                    if (!spi_semantic(io.sem, io.index)) return "vertex shader output index out of range";
                    break;
                case Sem::kPrimitiveId:
                    if (gs_ || o_.copy_shader) break;
                    return "unsupported vertex shader output";
                // USE_VTX_RENDER_TARGET_INDX "only valid for WGF Geometry Shader" (R6xx registers PA_CL_VS_OUT_CNTL)
                case Sem::kLayer:
                    if (o_.copy_shader) info_.layer = true;
                    if (gs_ || o_.copy_shader) break;
                    return "layer output of a vertex shader";
                default: return "unsupported vertex shader output";
                }
            } else if (io.sem == Sem::kDepth) {
                info_.depth = true;
            } else if (io.sem != Sem::kColor1 && (io.sem != Sem::kColor || io.index > 7)) {
                return "unsupported fragment shader output";
            }
        }
        return nullptr;
    }

    // GL 2.1 points without sprites (section 3.4.1) in place: the size rounded, the centre on GL's pixel grid in
    // window coordinates; outside the view volume in x or y the clipper gets the position as it is
    void point_grid() {
        int32_t pos = -1, ps = -1;
        for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
            if (m_.outputs[o].sem == Sem::kPosition) pos = static_cast<int32_t>(o);
            if (m_.outputs[o].sem == Sem::kPointSize) ps = static_cast<int32_t>(o);
        }
        if (pos < 0) return;
        const uint32_t p = out_base_ + static_cast<uint32_t>(pos), t = scratch(), k = scratch(), rows = scratch(kPointRows);
        for (uint32_t r = 0; r < kPointRows; ++r) { // the raw words; any index of the stride 0 buffer
            isa::Fetch f;
            f.resource = o_.point_resource, f.dst = static_cast<uint8_t>(rows + r), f.format = 34; // FMT_32_32_32_32
            f.num_format = 1, f.offset = 16 * r, f.src = 0, f.src_sel[0] = 0, f.fetch_type = 2;
            p_.fetch(f, true);
        }
        auto cv = [rows](uint32_t r, uint32_t c) { return isa::gpr(rows + r, c); };
        Src size = cv(kPointInv, 3);
        if (o_.point_grid == 2 && ps >= 0) { // clamped to [1, max_point_size] (pipe caps) before the rounding
            const R s{out_base_ + static_cast<uint32_t>(ps), 0};
            o2(isa::kMax, s, isa::gpr(s.gpr, 0), isa::one());
            o2(isa::kMin, s, isa::gpr(s.gpr, 0), isa::litf(4095.0f));
            o1(isa::kRndne, s, isa::gpr(s.gpr, 0));
            size = isa::gpr(s.gpr, 0);
        }
        // odd sizes floor(u) + 1/2, even ones floor(u + 1/2): k.x the 1/2 after, k.y before the floor
        o2(isa::kMulIeee, R{k, 0}, size, isa::half());
        o1(isa::kFract, R{k, 0}, isa::gpr(k, 0));
        o2(isa::kAdd, R{k, 1}, isa::half(), isa::neg(isa::gpr(k, 0)));
        o1(isa::kRecipIeee, R{k, 2}, isa::gpr(p, 3));
        o2(isa::kAdd, R{k, 3}, isa::gpr(p, 3), isa::neg(isa::absval(isa::gpr(p, 0))));
        o2(isa::kAdd, R{t, 2}, isa::gpr(p, 3), isa::neg(isa::absval(isa::gpr(p, 1))));
        o2(isa::kMin, R{k, 3}, isa::gpr(k, 3), isa::gpr(t, 2));
        o3(isa::kCndGe, R{k, 3}, isa::gpr(k, 3), isa::gpr(p, 3), isa::zero()); // above 0: inside, W > 0
        for (uint32_t c = 0; c < 2; ++c) { // window = c * (1 / w) * scale + offset as the software pipe
            const R u{t, c};
            o2(isa::kMulIeee, u, isa::gpr(p, c), isa::gpr(k, 2));
            o2(isa::kMulIeee, u, isa::gpr(t, c), cv(kPointView, c));
            o2(isa::kAdd, u, isa::gpr(t, c), cv(kPointView, 2 + c));
            if (c) o2(isa::kMulIeee, u, isa::gpr(t, c), cv(kPointInv, 2));
            o2(isa::kAdd, u, isa::gpr(t, c), isa::gpr(k, 1));
            o1(isa::kFloor, u, isa::gpr(t, c));
            o2(isa::kAdd, u, isa::gpr(t, c), isa::gpr(k, 0));
            if (c) o2(isa::kMulIeee, u, isa::gpr(t, c), cv(kPointInv, 2));
            o2(isa::kAdd, u, isa::gpr(t, c), isa::neg(cv(kPointView, 2 + c)));
            o2(isa::kMulIeee, u, isa::gpr(t, c), cv(kPointInv, c));
            o2(isa::kMulIeee, u, isa::gpr(t, c), isa::gpr(p, 3));
            o3(isa::kCndGt, R{p, c}, isa::gpr(k, 3), isa::gpr(t, c), isa::gpr(p, c));
        }
    }

    uint32_t scratch(uint32_t n = 1) {
        const uint32_t r = scratch_top_;
        scratch_top_ += n;
        if (scratch_top_ > o_.max_gprs) err_ = "too many registers";
        return r;
    }
    uint32_t cbank(uint16_t binding) const {
        for (const ConstPlace& c : info_.consts)
            if (c.binding == binding) return c.bank;
        return 0;
    }
    uint32_t cvec4s(uint16_t binding) const {
        for (const ConstPlace& c : info_.consts)
            if (c.binding == binding) return c.vec4s;
        return 0;
    }

    // ------------------------------------------------------------------ emission helpers

    void o1(uint16_t i, R d, Src a, bool cl = false) { p_.op1(i, d.gpr, d.chan, a, cl); }
    void o2(uint16_t i, R d, Src a, Src b, bool cl = false) { p_.op2(i, d.gpr, d.chan, a, b, cl); }
    // OP3 has no ABS: such operands go through a MOV
    // A third constant operand goes through a MOV: an op alone in its group has to suit ALU.Trans, which reads two
    // (ISA 4.4, 4.7.9), and the R700 reads at most two constant pairs Cn.xy / Cn.zw per group (R700 ISA 4.7.5)
    void o3(uint16_t i, R d, Src a, Src b, Src c, bool cl = false) {
        Src s[3] = {a, b, c};
        uint32_t pairs = 0, consts = 0;
        for (uint32_t k = 0; k < 3; ++k) {
            Src& x = s[k];
            bool fresh = isa::is_cfile(x.sel);
            for (uint32_t j = 0; j < k && fresh; ++j)
                if (isa::cfile_key(s[j]) == isa::cfile_key(x) && s[j].chan >> 1 == x.chan >> 1) fresh = false;
            const bool over = (isa::is_const(x.sel) && ++consts > 2) ||
                              (fresh && o_.chip == isa::Chip::kR700 && ++pairs > 2);
            if (x.abs || over) {
                const R t{scratch(), d.chan};
                o1(isa::kMov, t, x);
                x = rs(t);
            }
        }
        p_.op3(i, d.gpr, d.chan, s[0], s[1], s[2], cl);
    }
    void flag_alu(uint16_t inst, Src a, Src b) {
        isa::Alu x;
        x.inst = inst, x.write = false, x.nsrc = 2, x.src[0] = a, x.src[1] = b;
        p_.alu(x);
    }

    // Source k, component c, without modifiers
    Src raw(uint32_t k, uint32_t c) const {
        const S::Src& s = in_->src[k];
        if (pre_[k] >= 0) return isa::gpr(static_cast<uint32_t>(pre_[k]), c);
        const uint32_t sc = S::swz_comp(s.swizzle, static_cast<uint8_t>(c));
        switch (s.file) {
        case File::kTemp: return isa::gpr(temp_base_ + s.index, sc);
        case File::kInput: return isa::gpr(in_gpr_[s.index] + (gs_ && gs_pv_[s.index] && s.buf < nv_ ? s.buf : 0u), sc);
        case File::kOutput: return isa::gpr(out_base_ + s.index, sc);
        case File::kConst: return isa::kconst(cbank(s.buf), s.index, sc);
        case File::kImm: return imm(m_.imm[s.index * 4 + sc]);
        default: return isa::zero();
        }
    }
    static bool is_lit(const Src& s) { return s.sel >= isa::kSrc0 && s.sel <= isa::kSrcLiteral; }
    static uint32_t lit_value(const Src& s) {
        switch (s.sel) {
        case isa::kSrc0: return 0;
        case isa::kSrc1: return 0x3f800000;
        case isa::kSrc1Int: return 1;
        case isa::kSrcM1Int: return 0xffffffff;
        case isa::kSrcHalf: return 0x3f000000;
        default: return s.value;
        }
    }
    // With float modifiers (ABS first, then NEG)
    Src fsrc(uint32_t k, uint32_t c) const {
        const S::Src& s = in_->src[k];
        Src r = raw(k, c);
        if (is_lit(r)) return (s.abs || s.neg) ? imm(fold(lit_value(r), s.abs, s.neg)) : r;
        r.abs = s.abs, r.neg = s.neg;
        return r;
    }
    // With the modifiers as bit operations on the sign (Mov, Sel)
    Src bsrc(uint32_t k, uint32_t c) {
        const S::Src& s = in_->src[k];
        Src r = raw(k, c);
        if (!s.abs && !s.neg) return r;
        if (is_lit(r)) return imm(fold(lit_value(r), s.abs, s.neg));
        const R t{scratch(), c};
        if (s.abs) o2(isa::kAndInt, t, r, imm(0x7fffffff)), r = rs(t);
        if (s.neg) o2(isa::kXorInt, t, r, imm(0x80000000)), r = rs(t);
        return r;
    }

    // Sources that preload() puts into a scratch GPR first
    bool fetched(const S::Src& s) const {
        return s.rel != S::kNoRel || (gs_lazy_ && s.file == File::kInput && gs_pv_[s.index]);
    }

    // In-range test and clamped element of a relative index: valid.y = inrange, .z = index
    void index_clamp(uint32_t rel, uint8_t comp, uint32_t off, uint32_t len, uint32_t g) {
        Src idx = isa::gpr(temp_base_ + rel, comp);
        if (off) o2(isa::kAddInt, R{g, 0}, idx, imm(off)), idx = isa::gpr(g, 0);
        o2(isa::kSetGtUint, R{g, 1}, imm(len), idx);
        o2(isa::kMinUint, R{g, 2}, idx, imm(len - 1));
    }
    const S::TempArray* array_of(uint32_t index) const {
        for (const S::TempArray& a : m_.arrays)
            if (index >= a.first && index < a.first + a.len) return &a;
        return nullptr;
    }
    // Relative operand k into a scratch GPR, swizzled; out of range reads 0. Constants by a VTX fetch from the
    // buffer (AR does not index kcache constants, R600 ISA table 4.2), arrays of temporaries through AR.X
    bool preload(uint32_t k) {
        const S::Src& s = in_->src[k];
        if (gs_lazy_ && s.file == File::kInput && gs_pv_[s.index]) { // the vertex's vec4 from the ESGS ring
            const uint32_t v = scratch();
            isa::Fetch f;
            f.resource = o_.ring_resource, f.fetch_type = 2, f.dst = static_cast<uint8_t>(v);
            f.offset = static_cast<uint16_t>(16 * gs_slot_[s.index]);
            f.format = 34, f.num_format = 1, f.mega = 16; // FMT_32_32_32_32 integer: the raw words
            for (uint32_t c = 0; c < 4; ++c) f.dst_sel[c] = S::swz_comp(s.swizzle, static_cast<uint8_t>(c));
            uint32_t g = 0;
            if (s.rel == S::kNoRel) {
                const uint32_t n = s.buf < nv_ ? s.buf : 0u;
                f.src = kGsVtx[n][0], f.src_sel[0] = kGsVtx[n][1];
            } else { // the offset of the vertex chosen at run time
                g = scratch();
                index_clamp(s.rel, s.rel_comp, s.buf, nv_, g);
                p_.mova(isa::gpr(g, 2));
                isa::Alu x;
                x.inst = isa::kMov, x.dst = static_cast<uint8_t>(g), x.chan = 3, x.nsrc = 1;
                x.src[0] = Src{static_cast<uint16_t>(voff_), 0, false, false, 0, true};
                x.rel_span = static_cast<uint8_t>(nv_);
                p_.alu(x);
                f.src = static_cast<uint8_t>(g), f.src_sel[0] = 3;
            }
            p_.fetch(f, true);
            if (s.rel != S::kNoRel)
                for (uint32_t c = 0; c < 4; ++c) o3(isa::kCndEInt, R{v, c}, isa::gpr(g, 1), isa::zero(), isa::gpr(v, c));
            pre_[k] = static_cast<int32_t>(v);
            return true;
        }
        if (gs_ && s.file == File::kInput) { // a vertex chosen at run time
            if (!gs_pv_[s.index]) return err_ = "relative input of no vertex", false;
            const uint32_t g = scratch(), v = scratch();
            index_clamp(s.rel, s.rel_comp, s.buf, nv_, g);
            p_.mova(isa::gpr(g, 2));
            for (uint32_t c = 0; c < 4; ++c) {
                isa::Alu x;
                x.inst = isa::kMov, x.dst = static_cast<uint8_t>(v), x.chan = static_cast<uint8_t>(c), x.nsrc = 1;
                x.src[0] = Src{static_cast<uint16_t>(in_gpr_[s.index]), S::swz_comp(s.swizzle, static_cast<uint8_t>(c)), false, false, 0, true};
                x.rel_span = static_cast<uint8_t>(nv_);
                p_.alu(x);
            }
            for (uint32_t c = 0; c < 4; ++c) o3(isa::kCndEInt, R{v, c}, isa::gpr(g, 1), isa::zero(), isa::gpr(v, c));
            pre_[k] = static_cast<int32_t>(v);
            return true;
        }
        const bool cf = s.file == File::kConst;
        const S::TempArray* a = cf ? nullptr : array_of(s.index);
        if (!cf && (s.file != File::kTemp || !a)) return err_ = "relative operand outside of an array", false;
        const uint32_t off = cf ? s.index : s.index - a->first, len = cf ? cvec4s(s.buf) : a->len;
        if (!len) return err_ = "relative operand of an empty buffer", false;
        const uint32_t g = scratch(), v = scratch();
        index_clamp(s.rel, s.rel_comp, off, len, g);
        if (cf) {
            isa::Fetch f;
            f.resource = static_cast<uint8_t>(o_.cbuf_resource_base + cbank(s.buf));
            f.src = static_cast<uint8_t>(g), f.src_sel[0] = 2, f.dst = static_cast<uint8_t>(v);
            f.format = 34, f.num_format = 1, f.fetch_type = 2; // FMT_32_32_32_32 integer: the raw words
            for (uint32_t c = 0; c < 4; ++c) f.dst_sel[c] = S::swz_comp(s.swizzle, static_cast<uint8_t>(c));
            p_.fetch(f, true);
        } else {
            p_.mova(isa::gpr(g, 2));
            for (uint32_t c = 0; c < 4; ++c) {
                isa::Alu x;
                x.inst = isa::kMov, x.dst = static_cast<uint8_t>(v), x.chan = static_cast<uint8_t>(c), x.nsrc = 1;
                const uint8_t sc = S::swz_comp(s.swizzle, static_cast<uint8_t>(c));
                x.src[0] = Src{static_cast<uint16_t>(temp_base_ + a->first), sc, false, false, 0, true};
                x.rel_span = static_cast<uint8_t>(len);
                p_.alu(x);
            }
        }
        for (uint32_t c = 0; c < 4; ++c) o3(isa::kCndEInt, R{v, c}, isa::gpr(g, 1), isa::zero(), isa::gpr(v, c));
        pre_[k] = static_cast<int32_t>(v);
        return true;
    }

    // ------------------------------------------------------------------ destination

    struct Target {
        bool direct = true;
        uint32_t gpr = 0;
    };
    // Writes go straight to the destination unless it is relative or a later component reads an earlier one's result
    Target target(const S::Inst& in, bool whole) {
        Target t;
        const S::Dst& d = in.dst;
        const uint32_t dgpr = d.file == File::kOutput ? out_base_ + d.index : temp_base_ + d.index;
        bool clash = d.rel != S::kNoRel;
        for (uint32_t k = 0; k < S::op_info(in.op).srcs && !clash; ++k) {
            const S::Src& s = in.src[k];
            if (pre_[k] >= 0 || s.file != d.file || s.index != d.index || s.rel != S::kNoRel) continue;
            if (s.file != File::kTemp && s.file != File::kOutput) continue;
            if (whole) {
                clash = true;
                break;
            }
            for (uint32_t c2 = 0; c2 < 4 && !clash; ++c2) {
                if (!(d.mask >> c2 & 1)) continue;
                const uint32_t rc = S::swz_comp(s.swizzle, static_cast<uint8_t>(c2));
                if (rc < c2 && (d.mask >> rc & 1)) clash = true;
            }
        }
        if (clash) t.direct = false, t.gpr = scratch();
        else t.gpr = dgpr;
        return t;
    }
    // Copies the staged result into the destination (relative: only in range)
    void commit(const S::Inst& in, const Target& t) {
        if (t.direct) return;
        const S::Dst& d = in.dst;
        if (d.rel == S::kNoRel) {
            const uint32_t dgpr = d.file == File::kOutput ? out_base_ + d.index : temp_base_ + d.index;
            for (uint32_t c = 0; c < 4; ++c)
                if (d.mask >> c & 1) o1(isa::kMov, R{dgpr, c}, isa::gpr(t.gpr, c));
            return;
        }
        const S::TempArray* a = array_of(d.index);
        if (!a) return void(err_ = "relative destination outside of an array");
        const uint32_t base = temp_base_ + a->first, g = scratch(), v = scratch();
        index_clamp(d.rel, d.rel_comp, d.index - a->first, a->len, g);
        p_.mova(isa::gpr(g, 2));
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(d.mask >> c & 1)) continue;
            isa::Alu x;
            x.inst = isa::kMov, x.dst = static_cast<uint8_t>(v), x.chan = static_cast<uint8_t>(c), x.nsrc = 1;
            x.src[0] = Src{static_cast<uint16_t>(base), static_cast<uint8_t>(c), false, false, 0, true};
            x.rel_span = static_cast<uint8_t>(a->len);
            p_.alu(x);
            o3(isa::kCndEInt, R{v, c}, isa::gpr(g, 1), isa::gpr(v, c), isa::gpr(t.gpr, c));
            isa::Alu w;
            w.inst = isa::kMov, w.dst = static_cast<uint8_t>(base), w.dst_rel = true, w.chan = static_cast<uint8_t>(c);
            w.nsrc = 1, w.src[0] = isa::gpr(v, c), w.rel_span = static_cast<uint8_t>(a->len);
            p_.alu(w);
        }
    }

    // ------------------------------------------------------------------ prologue: inputs, outputs, flags

    const char* prologue() {
        if (cs_) {
            if (info_.cs_has_ids) {
                const uint32_t lx = m_.local_size[0] ? m_.local_size[0] : 1u;
                const uint32_t ly = m_.local_size[1] ? m_.local_size[1] : 1u;
                const uint32_t lz = m_.local_size[2] ? m_.local_size[2] : 1u;
                const uint32_t lsize = lx * ly * lz;
                const uint32_t b = info_.driver_bank, r0 = info_.cs_row;
                bool need_lid = false, need_gid = false, need_global = false, need_lidx = false;
                for (const S::Io& io : m_.inputs) {
                    need_lid |= io.sem == Sem::kLocalId;
                    need_gid |= io.sem == Sem::kGroupId;
                    need_global |= io.sem == Sem::kGlobalId;
                    need_lidx |= io.sem == Sem::kLocalIndex;
                }
                auto udiv_c = [&](Src x, uint32_t d, R q, R r, bool wq, bool wr) {
                    if (d <= 1) {
                        if (wq) o1(isa::kMov, q, x);
                        if (wr) o1(isa::kMov, r, isa::zero());
                    } else if ((d & (d - 1)) == 0) {
                        const uint32_t sh = static_cast<uint32_t>(__builtin_ctz(d));
                        if (wq) o2(isa::kLshrInt, q, x, imm(sh));
                        if (wr) o2(isa::kAndInt, r, x, imm(d - 1));
                    } else {
                        const uint32_t s = scratch(4);
                        udivmod(x, imm(d), q, r, wr, s, 0, wq);
                        scratch_top_ -= 4;
                    }
                };
                const uint32_t lidx_g = scratch(), lid_g = scratch(), grp_g = scratch();
                // R0.x = global linear invocation ID = group_linear * lsize + local_index
                udiv_c(isa::gpr(0, 0), lsize, R{grp_g, 3}, R{lidx_g, 0}, need_gid || need_global,
                       need_lid || need_global || need_lidx);
                if (need_lid || need_global) {
                    udiv_c(isa::gpr(lidx_g, 0), lx, R{lidx_g, 1}, R{lid_g, 0}, true, true);
                    udiv_c(isa::gpr(lidx_g, 1), ly, R{lid_g, 2}, R{lid_g, 1}, true, true);
                }
                if (need_gid || need_global) {
                    const uint32_t s = scratch(4);
                    udivmod(isa::gpr(grp_g, 3), isa::kconst(b, r0, 0), R{lidx_g, 2}, R{grp_g, 0}, true, s, 0, true);
                    udivmod(isa::gpr(lidx_g, 2), isa::kconst(b, r0, 1), R{grp_g, 2}, R{grp_g, 1}, true, s, 0, true);
                    scratch_top_ -= 4;
                }
                for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
                    const S::Io& io = m_.inputs[i];
                    const uint32_t g = in_gpr_[i];
                    if (io.sem == Sem::kLocalId) {
                        for (uint32_t c = 0; c < 3; ++c) o1(isa::kMov, R{g, c}, isa::gpr(lid_g, c));
                        o1(isa::kMov, R{g, 3}, isa::zero());
                    } else if (io.sem == Sem::kGroupId) {
                        for (uint32_t c = 0; c < 3; ++c) o1(isa::kMov, R{g, c}, isa::gpr(grp_g, c));
                        o1(isa::kMov, R{g, 3}, isa::zero());
                    } else if (io.sem == Sem::kGlobalId) {
                        const uint32_t ls[3] = {lx, ly, lz};
                        for (uint32_t c = 0; c < 3; ++c) {
                            if (ls[c] == 1) {
                                o1(isa::kMov, R{g, c}, isa::gpr(grp_g, c));
                            } else {
                                o2(isa::kMulloUint, R{g, c}, isa::gpr(grp_g, c), imm(ls[c]));
                                o2(isa::kAddInt, R{g, c}, isa::gpr(g, c), isa::gpr(lid_g, c));
                            }
                        }
                        o1(isa::kMov, R{g, 3}, isa::zero());
                    } else if (io.sem == Sem::kNumGroups) {
                        for (uint32_t c = 0; c < 3; ++c) o1(isa::kMov, R{g, c}, isa::kconst(b, r0, c));
                        o1(isa::kMov, R{g, 3}, isa::zero());
                    } else if (io.sem == Sem::kLocalIndex) {
                        o1(isa::kMov, R{g, 0}, isa::gpr(lidx_g, 0));
                        for (uint32_t c = 1; c < 4; ++c) o1(isa::kMov, R{g, c}, isa::zero());
                    }
                }
                scratch_top_ = scratch_base_;
            }
        } else if (gs_) {
            // the inputs of every vertex from the ESGS ring: a VTX fetch of resource stride 4 at the vertex's dword
            // offset (UNVERIFIED: Mesa r600_state.c:1756, sfn_shader_gs.cpp:332)
            uint32_t slot = 0;
            for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
                if (!gs_pv_[i]) {
                    o1(isa::kMov, R{in_gpr_[i], 0}, m_.inputs[i].sem == Sem::kPrimitiveId ? isa::gpr(0, 2) : isa::zero());
                    continue;
                }
                for (uint32_t v = 0; v < nv_ && !gs_lazy_; ++v) {
                    isa::Fetch f;
                    f.resource = o_.ring_resource, f.src = kGsVtx[v][0], f.src_sel[0] = kGsVtx[v][1], f.fetch_type = 2;
                    f.dst = static_cast<uint8_t>(in_gpr_[i] + v), f.offset = static_cast<uint16_t>(16 * slot);
                    f.format = 34, f.num_format = 1, f.mega = 16; // FMT_32_32_32_32 integer: the raw words
                    p_.fetch(f, true);
                }
                ++slot;
            }
            for (uint32_t v = 0; v < nv_ && gs_lazy_; ++v) o1(isa::kMov, R{voff_ + v, 0}, isa::gpr(kGsVtx[v][0], kGsVtx[v][1]));
            o1(isa::kMov, R{ebase_, 0}, isa::zero());
            // R6xx: a cut first, Mesa's workaround for GS threads without output (UNVERIFIED: sfn_shader_gs.cpp:157)
            if (o_.chip == isa::Chip::kR600) p_.cf(isa::kCfCutVertex);
        } else if (vs_) {
            if (o_.copy_shader) o2(isa::kAndInt, R{0, 0}, isa::gpr(0, 0), imm(0x3fffffff));
            if (o_.instance_base && !o_.copy_shader) { // R0.w from the packet's instance on: ids and divisor fetches
                const uint32_t g = scratch();
                isa::Fetch f;
                f.resource = o_.instance_base, f.fetch_type = 2, f.dst = static_cast<uint8_t>(g);
                f.format = 34, f.num_format = 1; // FMT_32_32_32_32 integer
                p_.fetch(f, true);
                o2(isa::kAddInt, R{0, 3}, isa::gpr(0, 3), isa::gpr(g, 0));
            }
            if (o_.edge_resource && !o_.copy_shader) { // the edge flag byte of vertex R0.x as 0 or 1
                info_.edge_flag = true;
                isa::Fetch f;
                f.resource = o_.edge_resource, f.dst = static_cast<uint8_t>(edge_), f.src = 0, f.src_sel[0] = 0;
                f.format = 1, f.num_format = 1; // FMT_8 integer
                p_.fetch(f, true);
                o2(isa::kSetNeInt, R{edge_, 0}, isa::gpr(edge_, 0), isa::zero());
                o2(isa::kAndInt, R{edge_, 0}, isa::gpr(edge_, 0), imm(1));
            }
            // UNVERIFIED: the VS of scenario A finds the primitive id in R0.z (Mesa sfn_shader_vs.cpp:524)
            if (o_.prim_id) o1(isa::kMov, R{pid_, 0}, isa::gpr(0, 2));
            for (uint32_t i = 0; i < m_.inputs.size(); ++i) {
                const S::Io& io = m_.inputs[i];
                const uint32_t g = in_gpr_[i];
                if (io.sem == Sem::kVertexId) {
                    o1(isa::kMov, R{g, 0}, isa::gpr(0, 0));
                    continue;
                }
                if (io.sem == Sem::kInstanceId) {
                    o1(isa::kMov, R{g, 0}, isa::gpr(0, 3));
                    continue;
                }
                const VsAttr& a = o_.attrs[io.index];
                isa::Fetch f;
                f.resource = a.resource, f.dst = static_cast<uint8_t>(g), f.format = a.format;
                f.num_format = a.num_format, f.signed_comp = a.signed_comp, f.srf_mode = a.srf_mode;
                f.offset = a.offset, f.mega = a.mega;
                for (uint32_t c = 0; c < 4; ++c) f.dst_sel[c] = a.dst_sel[c];
                if (a.divisor) {
                    f.fetch_type = 1;
                    f.src = static_cast<uint8_t>(g), f.src_sel[0] = 0;
                    if (a.divisor == 1) {
                        f.src = 0, f.src_sel[0] = 3;
                    } else {
                        const uint32_t s = scratch(4);
                        udivmod(isa::gpr(0, 3), imm(a.divisor), R{g, 0}, R{}, false, s, 0, true);
                    }
                } else {
                    f.src = 0, f.src_sel[0] = 0;
                    if (a.raw_index) f.fetch_type = 2;
                }
                p_.fetch(f, true);
            }
            scratch_top_ = scratch_base_;
        } else {
            if (info_.position_gpr >= 0) {
                const uint32_t g = static_cast<uint32_t>(info_.position_gpr);
                o1(isa::kRecipIeee, R{g, 3}, isa::gpr(g, 3)); // the SPI gives w, kFragCoord 1/w
                if (info_.driver_vec4s) {
                    const uint32_t b = info_.driver_bank;
                    o3(isa::kMulAddIeee, R{g, 1}, isa::gpr(g, 1), isa::kconst(b, 0, 0), isa::kconst(b, 0, 1));
                }
            }
            if (face_slot_ >= 0) {
                const uint32_t g = static_cast<uint32_t>(face_slot_);
                o2(isa::kSetNeInt, R{g, 0}, isa::gpr(g, 0), isa::zero());
            }
            if (o_.two_side)
                for (uint32_t i = 0; i < m_.inputs.size(); ++i)
                    if (m_.inputs[i].sem == Sem::kColor) {
                        const uint32_t f = in_gpr_[i], b = back_[i];
                        for (uint32_t c = 0; c < 4; ++c)
                            o3(isa::kCndEInt, R{f, c}, isa::gpr(static_cast<uint32_t>(face_slot_), 0), isa::gpr(b, c),
                               isa::gpr(f, c));
                    }
        }
        // Outputs not written unconditionally up front start at 0
        gpu::Vec<uint8_t> written;
        if (!written.resize(m_.outputs.size())) return "out of memory";
        for (const S::Inst& in : m_.code) {
            const S::OpClass cls = S::op_info(in.op).cls;
            if (cls == S::OpClass::kCtl && in.op != Op::kNop && in.op != Op::kKill) break;
            if (in.dst.file == File::kOutput && in.dst.rel == S::kNoRel) {
                bool reads = false; // a source that reads this output first
                for (uint32_t k = 0; k < S::op_info(in.op).srcs; ++k)
                    reads |= in.src[k].file == File::kOutput && in.src[k].index == in.dst.index;
                if (reads) break;
                written[in.dst.index] |= in.dst.mask;
            }
        }
        for (uint32_t o = 0; o < m_.outputs.size(); ++o)
            for (uint32_t c = 0; c < 4; ++c)
                if (!(written[o] >> c & 1)) o1(isa::kMov, R{out_base_ + o, c}, isa::zero());
        if (flag_used_) o1(isa::kMov, R{flag_, 0}, isa::zero());
        return err_;
    }

    // ------------------------------------------------------------------ control flow

    void note() {
        if (info_.pushes_at_loop_depth.size() < loops_ + 1) info_.pushes_at_loop_depth.resize(loops_ + 1);
        if (info_.pushes_at_loop_depth.size() > loops_ && info_.pushes_at_loop_depth[loops_] < pushes_)
            info_.pushes_at_loop_depth[loops_] = static_cast<uint8_t>(pushes_ < 255 ? pushes_ : 255);
    }
    void add_break(uint32_t at, uint32_t level) { pending_.push({at, level}); }
    int32_t inner_loop() const {
        for (uint32_t i = static_cast<uint32_t>(flow_.size()); i-- > 0;)
            if (flow_[i].loop) return static_cast<int32_t>(i);
        return -1;
    }
    void open_if(Src cond) {
        isa::Alu x;
        x.inst = isa::kPredSetNeInt, x.nsrc = 2, x.src[0] = cond, x.src[1] = isa::zero();
        p_.pred_push(x);
        ++pushes_;
        note();
        Flow f;
        f.a = p_.cf(isa::kCfJump);
        flow_.push(f);
    }
    void close_if() {
        const Flow f = flow_.back();
        flow_.pop();
        const uint32_t pop = p_.cf(isa::kCfPop, 0, 1);
        p_.patch(pop, pop + 1);
        p_.patch(f.b != ~0u ? f.b : f.a, pop);
        --pushes_;
    }
    void open_loop(bool wrap) {
        Flow f;
        f.loop = true, f.wrap = wrap, f.pushes = pushes_;
        f.a = p_.cf(isa::kCfLoopStartDx10);
        flow_.push(f);
        ++loops_;
        note();
    }
    // Lanes with cond != 0 leave the innermost loop (Break) or its iteration (Cont)
    void alu_leave(uint32_t kind, Src cond) {
        isa::Alu x;
        x.inst = isa::kPredSetEInt, x.nsrc = 2, x.src[0] = cond, x.src[1] = isa::zero();
        p_.pred_clause(x, kind);
        ++pushes_, note(), --pushes_; // "equivalent to PUSH, ALU, ELSE, CONTINUE, POP": counted as one push
    }
    const char* leave(Op op, Src cond) {
        const int32_t l = inner_loop();
        if (l < 0 || flow_[static_cast<uint32_t>(l)].wrap) return "Break outside of a loop";
        alu_leave(op == Op::kBreak ? isa::kCfAluBreak : isa::kCfAluContinue, cond);
        return nullptr;
    }
    void close_loop() {
        const Flow f = flow_.back();
        const uint32_t level = static_cast<uint32_t>(flow_.size() - 1);
        flow_.pop();
        const uint32_t end = p_.cf(isa::kCfLoopEnd, f.a + 1);
        p_.patch(f.a, end + 1);
        uint32_t keep = 0;
        for (uint32_t i = 0; i < pending_.size(); ++i)
            if (pending_[i].level == level) p_.patch(pending_[i].at, end);
            else pending_[keep++] = pending_[i];
        pending_.resize(keep);
        --loops_;
        if (f.ret && !f.wrap) { // pixels that returned in the loop leave the enclosing one too
            const int32_t outer = inner_loop();
            if (outer < 0) return void(err_ = "return flag outside of a loop");
            flow_[static_cast<uint32_t>(outer)].ret = true;
            alu_leave(isa::kCfAluBreak, isa::gpr(flag_, 0));
        }
    }
    // Ret of the lanes with cond != 0: the innermost loop is left, through the flag if it is not the wrapper
    void ret(Src cond) {
        const int32_t l = inner_loop();
        if (l < 0) return;
        Flow& f = flow_[static_cast<uint32_t>(l)];
        if (!f.wrap) {
            o2(isa::kSetNeInt, R{flag_, 0}, cond, isa::zero());
            cond = isa::gpr(flag_, 0);
            f.ret = true;
        }
        alu_leave(isa::kCfAluBreak, cond);
    }

    const char* control(const S::Inst& in) {
        switch (in.op) {
        case Op::kNop: case Op::kMemBar: return nullptr;
        case Op::kIf: open_if(raw(0, 0)); return nullptr;
        case Op::kElse: {
            Flow& f = flow_.back();
            f.b = p_.cf(isa::kCfElse);
            p_.patch(f.a, f.b);
            return nullptr;
        }
        case Op::kEndIf: close_if(); return nullptr;
        case Op::kLoop: open_loop(false); return nullptr;
        case Op::kEndLoop: close_loop(); return err_;
        case Op::kBreak: case Op::kCont: return leave(in.op, imm(0xffffffff));
        case Op::kRet: ret(imm(0xffffffff)); return nullptr;
        case Op::kEmit: {
            // every output to the GSVS ring, vertex n at n vec4s of a vertex; those past gs_max_vertices dropped
            const uint32_t n = info_.gs_vert_vec4s, g = scratch();
            o2(isa::kSetGtInt, R{g, 0}, imm(uint32_t{m_.gs_max_vertices} * n), isa::gpr(ebase_, 0));
            open_if(isa::gpr(g, 0));
            for (uint32_t o = 0; o < n; ++o) p_.mem_ring(4 * o, out_base_ + o, static_cast<int32_t>(ebase_));
            p_.cf(isa::kCfEmitVertex);
            o2(isa::kAddInt, R{ebase_, 0}, isa::gpr(ebase_, 0), imm(n));
            close_if();
            return err_;
        }
        case Op::kEndPrim: p_.cf(isa::kCfCutVertex); return nullptr;
        case Op::kKill: {
            const Src cond = in.src[0].file == File::kNone ? imm(0xffffffff) : raw(0, 0);
            flag_alu(isa::kKillNeInt, cond, isa::zero());
            const int32_t l = inner_loop();
            if (l >= 0 && !flow_[static_cast<uint32_t>(l)].wrap) ret(cond); // killed pixels stop like a Ret
            return nullptr;
        }
        default: return "unsupported control flow op";
        }
    }

    // ------------------------------------------------------------------ arithmetic

    // q, r = x / y, x % y unsigned, 0 for y = 0; s: four scratch GPRs, chan c
    void udivmod(Src x, Src y, R q, R r, bool want_r, uint32_t s, uint32_t c, bool want_q = true) {
        const R a{s, c}, b{s + 1, c}, z{s + 2, c}, e{s + 3, c};
        o2(isa::kMaxUint, a, y, imm(1));
        o1(isa::kUintToFlt, b, rs(a));
        o1(isa::kRecipIeee, b, rs(b));
        o2(isa::kMulIeee, b, rs(b), imm(0x4f7ffff0)); // 2^32 - 2^13: below 2^32 / y for a RECIP within 4 ulp
        o1(isa::kFltToUint, z, rs(b));
        o2(isa::kSubInt, b, isa::zero(), rs(a));
        o2(isa::kMulloUint, b, rs(b), rs(z));
        o2(isa::kMulhiUint, b, rs(z), rs(b));
        o2(isa::kAddInt, z, rs(z), rs(b));
        o2(isa::kMulhiUint, e, x, rs(z));
        o2(isa::kMulloUint, b, rs(e), rs(a));
        o2(isa::kSubInt, b, x, rs(b));
        for (uint32_t i = 0; i < 2; ++i) { // the estimate is at most two below the quotient
            o2(isa::kSetGeUint, z, rs(b), rs(a));
            o2(isa::kSubInt, e, rs(e), rs(z));
            o2(isa::kAndInt, z, rs(z), rs(a));
            o2(isa::kSubInt, b, rs(b), rs(z));
        }
        if (want_q) o3(isa::kCndEInt, q, y, isa::zero(), rs(e));
        if (want_r) o3(isa::kCndEInt, r, y, isa::zero(), rs(b));
    }

    // One component of a component-wise op into t
    void scalar(const S::Inst& in, uint32_t c, R t) {
        const bool sat = in.dst.sat;
        switch (in.op) {
        case Op::kMov:
            if (sat) o1(isa::kMov, t, fsrc(0, c), true);
            else if (in.src[0].abs || in.src[0].neg) {
                const S::Src& s = in.src[0];
                Src r = raw(0, c);
                if (is_lit(r)) return o1(isa::kMov, t, imm(fold(lit_value(r), s.abs, s.neg)));
                if (s.abs) o2(isa::kAndInt, t, r, imm(0x7fffffff)), r = rs(t);
                if (s.neg) o2(isa::kXorInt, t, r, imm(0x80000000));
            } else {
                o1(isa::kMov, t, raw(0, c));
            }
            return;
        case Op::kSel: {
            const Src k = bsrc(0, c), a = bsrc(1, c), b = bsrc(2, c);
            o3(isa::kCndEInt, t, k, b, a);
            if (sat) o1(isa::kMov, t, rs(t), true);
            return;
        }
        case Op::kAdd: return o2(isa::kAdd, t, fsrc(0, c), fsrc(1, c), sat);
        case Op::kMul: return o2(isa::kMulIeee, t, fsrc(0, c), fsrc(1, c), sat);
        case Op::kMad:
            if (in.exact) { // MULADD_IEEE may be fused (UNVERIFIED): precise keeps two roundings
                const R s{scratch(), c};
                o2(isa::kMulIeee, s, fsrc(0, c), fsrc(1, c));
                return o2(isa::kAdd, t, rs(s), fsrc(2, c), sat);
            }
            return o3(isa::kMulAddIeee, t, fsrc(0, c), fsrc(1, c), fsrc(2, c), sat);
        case Op::kDiv: {
            const R s{scratch(), c};
            o1(isa::kRecipIeee, s, fsrc(1, c));
            return o2(isa::kMulIeee, t, fsrc(0, c), rs(s), sat);
        }
        case Op::kMin: return o2(isa::kMinDx10, t, fsrc(0, c), fsrc(1, c), sat);
        case Op::kMax: return o2(isa::kMaxDx10, t, fsrc(0, c), fsrc(1, c), sat);
        case Op::kRcp: return o1(isa::kRecipIeee, t, fsrc(0, c), sat);
        case Op::kRsq: return o1(isa::kRecipSqrtIeee, t, fsrc(0, c), sat);
        case Op::kSqrt: return o1(isa::kSqrtIeee, t, fsrc(0, c), sat);
        case Op::kExp2: return o1(isa::kExpIeee, t, fsrc(0, c), sat);
        case Op::kLog2: return o1(isa::kLogIeee, t, fsrc(0, c), sat);
        case Op::kPow: { // MUL: 0 * inf = 0, so x^0 = 1 for all x
            const R s{scratch(), c};
            o1(isa::kLogIeee, s, fsrc(0, c));
            o2(isa::kMul, s, fsrc(1, c), rs(s));
            return o1(isa::kExpIeee, t, rs(s), sat);
        }
        case Op::kSin: case Op::kCos: { // ISA: SIN/COS take [-pi, pi]
            const R s{scratch(), c};
            o3(isa::kMulAdd, s, fsrc(0, c), immf(kInv2Pi), isa::half());
            o1(isa::kFract, s, rs(s));
            if (o_.sin_normalized) o2(isa::kAdd, s, rs(s), immf(-0.5f));
            else o3(isa::kMulAdd, s, rs(s), immf(k2Pi), immf(-kPi));
            return o1(in.op == Op::kSin ? isa::kSin : isa::kCos, t, rs(s), sat);
        }
        case Op::kFloor: return o1(isa::kFloor, t, fsrc(0, c), sat);
        case Op::kCeil: return o1(isa::kCeil, t, fsrc(0, c), sat);
        case Op::kFract: return o1(isa::kFract, t, fsrc(0, c), sat);
        case Op::kTrunc: return o1(isa::kTrunc, t, fsrc(0, c), sat);
        case Op::kRound: return o1(isa::kRndne, t, fsrc(0, c), sat);
        case Op::kSign: { // (x > 0) - (x < 0): NaN and -0 give +0
            const R p{scratch(), c}, n{scratch(), c};
            o2(isa::kSetGt, p, fsrc(0, c), isa::zero());
            o2(isa::kSetGt, n, isa::zero(), fsrc(0, c));
            return o2(isa::kAdd, t, rs(p), isa::neg(rs(n)), sat);
        }
        case Op::kSlt: return o2(isa::kSetGtDx10, t, fsrc(1, c), fsrc(0, c));
        case Op::kSle: return o2(isa::kSetGeDx10, t, fsrc(1, c), fsrc(0, c));
        case Op::kSeq: return o2(isa::kSetEDx10, t, fsrc(0, c), fsrc(1, c));
        case Op::kSne: return o2(isa::kSetNeDx10, t, fsrc(0, c), fsrc(1, c));
        case Op::kSge: return o2(isa::kSetGeDx10, t, fsrc(0, c), fsrc(1, c));
        case Op::kSgt: return o2(isa::kSetGtDx10, t, fsrc(0, c), fsrc(1, c));
        case Op::kIAdd: return o2(isa::kAddInt, t, raw(0, c), raw(1, c));
        case Op::kISub: return o2(isa::kSubInt, t, raw(0, c), raw(1, c));
        case Op::kIMul: return o2(isa::kMulloInt, t, raw(0, c), raw(1, c));
        case Op::kINeg: return o2(isa::kSubInt, t, isa::zero(), raw(0, c));
        case Op::kIAbs: {
            const R s{scratch(), c};
            o2(isa::kSubInt, s, isa::zero(), raw(0, c));
            return o2(isa::kMaxInt, t, raw(0, c), rs(s));
        }
        case Op::kIMin: return o2(isa::kMinInt, t, raw(0, c), raw(1, c));
        case Op::kIMax: return o2(isa::kMaxInt, t, raw(0, c), raw(1, c));
        case Op::kUMin: return o2(isa::kMinUint, t, raw(0, c), raw(1, c));
        case Op::kUMax: return o2(isa::kMaxUint, t, raw(0, c), raw(1, c));
        case Op::kShl: case Op::kIShr: case Op::kUShr: {
            Src n = raw(1, c);
            if (is_lit(n)) {
                n = imm(lit_value(n) & 31);
            } else {
                const R s{scratch(), c};
                o2(isa::kAndInt, s, n, imm(31));
                n = rs(s);
            }
            const uint16_t op = in.op == Op::kShl ? isa::kLshlInt : in.op == Op::kIShr ? isa::kAshrInt : isa::kLshrInt;
            return o2(op, t, raw(0, c), n);
        }
        case Op::kAnd: return o2(isa::kAndInt, t, raw(0, c), raw(1, c));
        case Op::kOr: return o2(isa::kOrInt, t, raw(0, c), raw(1, c));
        case Op::kXor: return o2(isa::kXorInt, t, raw(0, c), raw(1, c));
        case Op::kNot: return o1(isa::kNotInt, t, raw(0, c));
        case Op::kILt: return o2(isa::kSetGtInt, t, raw(1, c), raw(0, c));
        case Op::kIGe: return o2(isa::kSetGeInt, t, raw(0, c), raw(1, c));
        case Op::kIEq: return o2(isa::kSetEInt, t, raw(0, c), raw(1, c));
        case Op::kINe: return o2(isa::kSetNeInt, t, raw(0, c), raw(1, c));
        case Op::kULt: return o2(isa::kSetGtUint, t, raw(1, c), raw(0, c));
        case Op::kUGe: return o2(isa::kSetGeUint, t, raw(0, c), raw(1, c));
        case Op::kI2F: return o1(isa::kIntToFlt, t, raw(0, c));
        case Op::kU2F: return o1(isa::kUintToFlt, t, raw(0, c));
        case Op::kF2I: { // FLT_TO_INT keeps the low bits of large values: clamp, then saturate the top
            const R s{scratch(), c}, g{scratch(), c};
            o2(isa::kMaxDx10, s, raw(0, c), imm(0xcf000000));
            o2(isa::kMinDx10, s, rs(s), imm(0x4effffff));
            o1(isa::kFltToInt, s, rs(s));
            o2(isa::kSetGeDx10, g, raw(0, c), imm(0x4f000000));
            return o3(isa::kCndEInt, t, rs(g), rs(s), imm(0x7fffffff));
        }
        case Op::kF2U: {
            const R s{scratch(), c}, g{scratch(), c};
            o2(isa::kMaxDx10, s, raw(0, c), isa::zero());
            o2(isa::kMinDx10, s, rs(s), imm(0x4f7fffff));
            o1(isa::kFltToUint, s, rs(s));
            o2(isa::kSetGeDx10, g, raw(0, c), imm(0x4f800000));
            return o3(isa::kCndEInt, t, rs(g), rs(s), imm(0xffffffff));
        }
        case Op::kUDiv: case Op::kUMod: {
            const uint32_t s = scratch(4);
            return udivmod(raw(0, c), raw(1, c), t, t, in.op == Op::kUMod, s, c, in.op == Op::kUDiv);
        }
        case Op::kIDiv: case Op::kIMod: { // on magnitudes, the sign of the quotient or of the dividend after
            const uint32_t s = scratch(4);
            const R ax{scratch(), c}, ay{scratch(), c}, n{scratch(), c};
            o2(isa::kSubInt, n, isa::zero(), raw(0, c));
            o2(isa::kMaxInt, ax, raw(0, c), rs(n));
            o2(isa::kSubInt, n, isa::zero(), raw(1, c));
            o2(isa::kMaxInt, ay, raw(1, c), rs(n));
            const R v{ax.gpr, c}; // the magnitude result replaces |x|
            udivmod(rs(ax), rs(ay), v, v, in.op == Op::kIMod, s, c, in.op == Op::kIDiv);
            if (in.op == Op::kIDiv) o2(isa::kXorInt, n, raw(0, c), raw(1, c)), o2(isa::kSetGtInt, n, isa::zero(), rs(n));
            else o2(isa::kSetGtInt, n, isa::zero(), raw(0, c));
            o2(isa::kSubInt, ay, isa::zero(), rs(v));
            return o3(isa::kCndEInt, t, rs(n), rs(v), rs(ay));
        }
        default: err_ = "unsupported op"; return;
        }
    }

    const char* componentwise(const S::Inst& in) {
        const Target t = target(in, false);
        for (uint32_t c = 0; c < 4 && !err_; ++c)
            if (in.dst.mask >> c & 1) scalar(in, c, R{t.gpr, c});
        commit(in, t);
        return err_;
    }

    const char* dot(const S::Inst& in) {
        const uint32_t n = in.op == Op::kDp2 ? 2 : in.op == Op::kDp3 ? 3 : 4;
        const Target t = target(in, true);
        // The four slots share one group: operands other than a GPR read in place go through a GPR first
        Src a[4], b[4];
        for (uint32_t k = 0; k < 2; ++k) {
            Src* v = k ? b : a;
            bool plain = true;
            for (uint32_t c = 0; c < n; ++c) {
                v[c] = fsrc(k, c);
                plain &= isa::is_gpr(v[c].sel) && v[c].chan == c && v[c].sel == v[0].sel;
            }
            if (!plain) {
                const uint32_t g = scratch();
                for (uint32_t c = 0; c < n; ++c) o1(isa::kMov, R{g, c}, v[c]), v[c] = isa::gpr(g, c);
            }
            for (uint32_t c = n; c < 4; ++c) v[c] = isa::zero();
        }
        p_.reduce4(isa::kDot4Ieee, t.gpr, in.dst.mask, a, b, in.dst.sat);
        commit(in, t);
        return err_;
    }

    // ------------------------------------------------------------------ texturing and derivatives

    // GPR that holds source k with the components in sel (copied unless it is a plain register)
    uint32_t vector(uint32_t k, bool mods, uint8_t sel[4]) {
        const S::Src& s = in_->src[k];
        const bool m = mods && (s.abs || s.neg);
        if (!m && pre_[k] >= 0) {
            for (uint32_t c = 0; c < 4; ++c) sel[c] = static_cast<uint8_t>(c);
            return static_cast<uint32_t>(pre_[k]);
        }
        if (!m && (s.file == File::kTemp || s.file == File::kInput || s.file == File::kOutput)) {
            for (uint32_t c = 0; c < 4; ++c) sel[c] = S::swz_comp(s.swizzle, static_cast<uint8_t>(c));
            return s.file == File::kTemp ? temp_base_ + s.index : s.file == File::kInput ? in_gpr_[s.index] : out_base_ + s.index;
        }
        const uint32_t g = scratch();
        for (uint32_t c = 0; c < 4; ++c) {
            o1(isa::kMov, R{g, c}, mods ? fsrc(k, c) : raw(k, c));
            sel[c] = static_cast<uint8_t>(c);
        }
        return g;
    }

    // Fetch of a texture op into the destination (dst_sel per write mask)
    void tex_fetch(const S::Inst& in, isa::Fetch& f) {
        const bool plain = !in.dst.sat && in.dst.rel == S::kNoRel;
        const uint32_t dgpr = in.dst.file == File::kOutput ? out_base_ + in.dst.index : temp_base_ + in.dst.index;
        const uint8_t remap[4] = {f.dst_sel[0], f.dst_sel[1], f.dst_sel[2], f.dst_sel[3]};
        const uint32_t g = plain ? dgpr : scratch();
        f.dst = static_cast<uint8_t>(g);
        for (uint32_t c = 0; c < 4; ++c) f.dst_sel[c] = in.dst.mask >> c & 1 ? remap[c] : 7;
        f.whole_quad = !vs_ && !cs_;
        p_.fetch(f, false);
        if (plain) return;
        if (in.dst.sat)
            for (uint32_t c = 0; c < 4; ++c)
                if (in.dst.mask >> c & 1) o1(isa::kMov, R{g, c}, isa::gpr(g, c), true);
        Target t;
        t.direct = false, t.gpr = g;
        commit(in, t);
    }

    const char* deriv(const S::Inst& in) {
        if (vs_ || cs_) { // no neighbours: 0
            const Target t = target(in, false);
            for (uint32_t c = 0; c < 4; ++c)
                if (in.dst.mask >> c & 1) o1(isa::kMov, R{t.gpr, c}, isa::zero());
            commit(in, t);
            return err_;
        }
        isa::Fetch f;
        f.inst = in.op == Op::kDdx ? isa::kTexGetGradH : isa::kTexGetGradV;
        uint8_t sel[4];
        f.src = static_cast<uint8_t>(vector(0, true, sel));
        for (uint32_t c = 0; c < 4; ++c) f.src_sel[c] = sel[c];
        tex_fetch(in, f);
        return err_;
    }

    // texelFetch of a buffer by a VTX fetch in the resource's format (out of range: zeros, CLAMP_X 0), then its
    // components picked by the unit's masks; textureSize from the driver constants
    const char* tex_buffer(const S::Inst& in) {
        const uint32_t b = info_.driver_bank, row = info_.buffer_row + in.unit * kBufferRows;
        if (in.op != Op::kTxf && in.op != Op::kTxs) return "buffer textures only take Txf and Txs";
        const Target t = target(in, true);
        if (in.op == Op::kTxs) {
            for (uint32_t c = 0; c < 4; ++c)
                if (in.dst.mask >> c & 1) o1(isa::kMov, R{t.gpr, c}, c ? isa::zero() : isa::kconst(b, row + kBufSize, 0));
            commit(in, t);
            return err_;
        }
        const uint32_t g = scratch(), v = scratch(), a = scratch(), m = scratch();
        o1(isa::kMov, R{g, 0}, raw(0, 0));
        isa::Fetch f;
        f.resource = static_cast<uint8_t>(o_.tex_resource_base + in.unit);
        f.src = static_cast<uint8_t>(g), f.src_sel[0] = 0, f.dst = static_cast<uint8_t>(v);
        f.fetch_type = 2, f.const_fields = true;
        p_.fetch(f, true);
        for (uint32_t c = 0; c < 4; ++c) {
            if (!(in.dst.mask >> c & 1)) continue;
            for (uint32_t k = 0; k < 4; ++k) {
                const R into = k ? R{m, c} : R{a, c};
                o2(isa::kAndInt, into, isa::gpr(v, k), isa::kconst(b, row + kBufMaskX + k, c));
                if (k) o2(isa::kOrInt, R{a, c}, isa::gpr(a, c), isa::gpr(m, c));
            }
            o2(isa::kOrInt, R{t.gpr, c}, isa::gpr(a, c), isa::kconst(b, row + kBufOr, c));
        }
        commit(in, t);
        return err_;
    }

    const char* tex(const S::Inst& in) {
        const TexTarget tt = in.target;
        if (tt == TexTarget::kCubeArray || tt == TexTarget::kShadowCubeArray) return "cube map arrays are not supported";
        if (tt == TexTarget::kBuffer) return tex_buffer(in);
        // multisampled: LD with the sample in W (R600 ISA TEX_INST_LD; DIM 2D_MSAA), the size by RESINFO
        if (S::is_ms(tt) && in.op != Op::kTxf && in.op != Op::kTxs) return "multisample textures only take Txf and Txs";
        const bool sh = shadow(tt), arr = layered(tt), cb = cube(tt), rc = rect(tt);
        const uint32_t n = coords(tt), layer = n, ref = n + (arr ? 1 : 0);
        isa::Fetch f;
        f.resource = static_cast<uint8_t>(o_.tex_resource_base + in.unit);
        f.sampler = static_cast<uint8_t>(o_.sampler_base + in.unit);
        for (uint32_t k = 0; k < 3; ++k) f.texel_off[k] = static_cast<int8_t>(2 * in.offset[k]);
        if (in.op == Op::kTxs) {
            f.inst = isa::kTexGetResinfo;
            const uint32_t g = scratch();
            o1(isa::kMov, R{g, 0}, S::is_ms(tt) ? isa::zero() : raw(0, 0));
            f.src = static_cast<uint8_t>(g);
            if (tt == TexTarget::k1DArray || tt == TexTarget::kShadow1DArray) f.dst_sel[1] = 2; // layers in the depth
            tex_fetch(in, f);
            return err_;
        }
        if (in.op == Op::kTxf) {
            if (cb) return "Txf of a cube map";
            f.inst = isa::kTexLd;
            for (bool& b : f.normalized) b = false;
            const uint32_t g = scratch();
            for (uint32_t c = 0; c < 3; ++c) o1(isa::kMov, R{g, c}, c < n + (arr ? 1u : 0u) ? raw(0, c) : isa::zero());
            o1(isa::kMov, R{g, 3}, raw(1, 0));
            f.src = static_cast<uint8_t>(g);
            tex_fetch(in, f);
            return err_;
        }
        if ((in.op == Op::kTxp && (arr || cb)) || (in.op == Op::kTxd && cb)) return "unsupported texture op on a cube map";
        if (sh && cb && in.op != Op::kTex) return "shadow cube maps only take Tex";
        // Coordinates in hardware order: s, t, r or face, layer in z (1D arrays also y), reference or LOD in w
        const uint32_t T = scratch();
        R rq{};
        if (in.op == Op::kTxp) {
            rq = R{scratch(), 3};
            o1(isa::kRecipIeee, rq, fsrc(0, 3));
        }
        auto value = [&](uint32_t c, R into) {
            if (in.op == Op::kTxp) o2(isa::kMulIeee, into, fsrc(0, c), rs(rq));
            else o1(isa::kMov, into, fsrc(0, c));
        };
        if (cb) {
            const uint32_t V = scratch(), C = scratch();
            for (uint32_t c = 0; c < 3; ++c) o1(isa::kMov, R{V, c}, fsrc(0, c));
            const Src a[4] = {isa::gpr(V, 2), isa::gpr(V, 2), isa::gpr(V, 0), isa::gpr(V, 1)};
            const Src b[4] = {isa::gpr(V, 1), isa::gpr(V, 0), isa::gpr(V, 2), isa::gpr(V, 2)};
            p_.reduce4(isa::kCube, C, 0xf, a, b);
            const R r{scratch(), 2};
            o1(isa::kRecipIeee, r, isa::absval(isa::gpr(C, 2)));
            o3(isa::kMulAdd, R{T, 0}, isa::gpr(C, 1), rs(r), immf(1.5f));
            o3(isa::kMulAdd, R{T, 1}, isa::gpr(C, 0), rs(r), immf(1.5f));
            o1(isa::kMov, R{T, 2}, isa::gpr(C, 3));
        } else {
            for (uint32_t c = 0; c < 3; ++c)
                if (c < n) value(c, R{T, c});
                else o1(isa::kMov, R{T, c}, isa::zero());
        }
        if (rc) f.normalized[0] = f.normalized[1] = false;
        if (arr) { // the layer is rounded to the nearest (half to even, as the GL specifications allow)
            o1(isa::kRndne, R{T, 2}, fsrc(0, layer));
            if (n == 1) o1(isa::kMov, R{T, 1}, isa::gpr(T, 2)), f.normalized[1] = false;
            f.normalized[2] = false;
        }
        if (sh) value(ref, R{T, 3});
        else o1(isa::kMov, R{T, 3}, isa::zero());
        f.src = static_cast<uint8_t>(T);
        Op op = in.op == Op::kTxp ? Op::kTex : in.op;
        Src lod = isa::zero();
        if ((vs_ || cs_) && (op == Op::kTex || op == Op::kTxb)) { // no derivatives: LOD 0 plus a bias
            lod = op == Op::kTxb ? fsrc(1, 0) : isa::zero();
            op = Op::kTxl;
        } else if (op == Op::kTxl) {
            lod = fsrc(1, 0);
        }
        switch (op) {
        case Op::kTex: f.inst = sh ? uint8_t{isa::kTexSampleC} : uint8_t{isa::kTexSample}; break;
        case Op::kTxb:
            if (!sh) {
                f.inst = isa::kTexSampleLb; // bias in w (UNVERIFIED, Mesa: the ISA names only the LOD_BIAS field)
                o1(isa::kMov, R{T, 3}, fsrc(1, 0));
                break;
            }
            // Shadow: SAMPLE_C_G with the gradients scaled by 2^bias
            {
                const uint32_t H = scratch(), Vv = scratch();
                isa::Fetch g;
                g.inst = isa::kTexGetGradH, g.src = static_cast<uint8_t>(T), g.dst = static_cast<uint8_t>(H);
                g.whole_quad = true;
                p_.fetch(g, false);
                g.inst = isa::kTexGetGradV, g.dst = static_cast<uint8_t>(Vv);
                p_.fetch(g, false);
                const R e{scratch(), 0};
                o1(isa::kExpIeee, e, fsrc(1, 0));
                for (uint32_t c = 0; c < 3; ++c) {
                    o2(isa::kMulIeee, R{H, c}, isa::gpr(H, c), rs(e));
                    o2(isa::kMulIeee, R{Vv, c}, isa::gpr(Vv, c), rs(e));
                }
                set_gradients(H, Vv, n);
                f.inst = isa::kTexSampleCG;
            }
            break;
        case Op::kTxl:
            if (!sh) {
                f.inst = isa::kTexSampleL;
                o1(isa::kMov, R{T, 3}, lod);
                break;
            }
            // Shadow with a LOD: SAMPLE_C_G with gradients of that LOD along s and t
            {
                const uint32_t H = scratch(), Vv = scratch(), Z = scratch();
                const R e{scratch(), 0};
                o1(isa::kExpIeee, e, lod);
                for (uint32_t c = 0; c < 4; ++c) o1(isa::kMov, R{H, c}, isa::zero()), o1(isa::kMov, R{Vv, c}, isa::zero());
                if (rc) {
                    o1(isa::kMov, R{H, 0}, rs(e));
                    o1(isa::kMov, R{Vv, 1}, rs(e));
                } else {
                    isa::Fetch q;
                    q.inst = isa::kTexGetResinfo, q.resource = f.resource, q.sampler = f.sampler;
                    o1(isa::kMov, R{Z, 0}, isa::zero());
                    q.src = static_cast<uint8_t>(Z), q.dst = static_cast<uint8_t>(Z);
                    p_.fetch(q, false);
                    for (uint32_t c = 0; c < 2; ++c) {
                        o1(isa::kUintToFlt, R{Z, c}, isa::gpr(Z, c));
                        o1(isa::kRecipIeee, R{Z, c}, isa::gpr(Z, c));
                    }
                    o2(isa::kMulIeee, R{H, 0}, rs(e), isa::gpr(Z, 0));
                    if (n > 1) o2(isa::kMulIeee, R{Vv, 1}, rs(e), isa::gpr(Z, 1));
                }
                set_gradients(H, Vv, n);
                f.inst = isa::kTexSampleCG;
            }
            break;
        case Op::kTxd: {
            uint8_t sx[4], sy[4];
            const uint32_t H = vector(1, true, sx), Vv = vector(2, true, sy);
            isa::Fetch g;
            g.inst = isa::kTexSetGradH, g.src = static_cast<uint8_t>(H);
            for (uint32_t c = 0; c < 4; ++c) g.src_sel[c] = c < n ? sx[c] : 4;
            p_.fetch(g, false);
            g.inst = isa::kTexSetGradV, g.src = static_cast<uint8_t>(Vv);
            for (uint32_t c = 0; c < 4; ++c) g.src_sel[c] = c < n ? sy[c] : 4;
            p_.fetch(g, false);
            f.inst = sh ? uint8_t{isa::kTexSampleCG} : uint8_t{isa::kTexSampleG};
            break;
        }
        default: return "unsupported texture op";
        }
        tex_fetch(in, f);
        return err_;
    }
    // SET_GRADIENTS_H/V of the first n components of GPRs h, v
    void set_gradients(uint32_t h, uint32_t v, uint32_t n) {
        isa::Fetch g;
        g.inst = isa::kTexSetGradH, g.src = static_cast<uint8_t>(h);
        for (uint32_t c = 0; c < 4; ++c) g.src_sel[c] = static_cast<uint8_t>(c < n ? c : 4);
        p_.fetch(g, false);
        g.inst = isa::kTexSetGradV, g.src = static_cast<uint8_t>(v);
        p_.fetch(g, false);
    }

    // ------------------------------------------------------------------ compute storage buffers

    const char* mem_op(const S::Inst& in) {
        if (in.op == Op::kLdG) {
            const Target t = target(in, true);
            const uint32_t idx = scratch();
            o2(isa::kLshrInt, R{idx, 0}, raw(0, 0), imm(2));
            uint32_t hi = 0;
            for (uint32_t c = 0; c < 4; ++c)
                if (in.dst.mask >> c & 1) hi = c;
            static constexpr uint8_t kFmt[4] = {13, 29, 47, 34}; // FMT_32, 32_32, 32_32_32, 32_32_32_32
            isa::Fetch f;
            f.resource = static_cast<uint8_t>(o_.sbuf_resource_base + in.unit);
            f.src = static_cast<uint8_t>(idx), f.src_sel[0] = 0;
            f.dst = static_cast<uint8_t>(t.gpr);
            f.format = kFmt[hi], f.num_format = 1, f.fetch_type = 2; // integer raw words, NO_INDEX_OFFSET
            f.mega = static_cast<uint8_t>(4 * (hi + 1));
            for (uint32_t c = 0; c < 4; ++c) f.dst_sel[c] = (in.dst.mask >> c & 1) ? static_cast<uint8_t>(c) : 7;
            p_.fetch(f, true);
            commit(in, t);
            return err_;
        }
        if (in.op == Op::kStG) {
            const uint32_t idx = scratch(), val = scratch();
            o2(isa::kLshrInt, R{idx, 0}, raw(0, 0), imm(2));
            for (uint32_t c = 0; c < 4; ++c)
                if (in.dst.mask >> c & 1) o1(isa::kMov, R{val, c}, raw(1, c));
            p_.mem_stream_ind(in.unit, idx, val, in.dst.mask);
            return err_;
        }
        return "unsupported memory op";
    }

    // ------------------------------------------------------------------ dispatch

    const char* inst(const S::Inst& in) {
        const S::OpInfo& oi = S::op_info(in.op);
        for (uint32_t k = 0; k < 3; ++k) pre_[k] = -1;
        for (uint32_t k = 0; k < oi.srcs; ++k)
            if (fetched(in.src[k]) && !preload(k)) return err_;
        if (oi.cls == S::OpClass::kCtl) return control(in);
        if (oi.cls == S::OpClass::kMem) return mem_op(in);
        switch (in.op) {
        case Op::kDp2: case Op::kDp3: case Op::kDp4: return dot(in);
        case Op::kDdx: case Op::kDdy: return deriv(in);
        default: break;
        }
        if (oi.cls == S::OpClass::kTex) return tex(in);
        return componentwise(in);
    }

    // ------------------------------------------------------------------ exports

    void add_export(isa::Export type, uint32_t base, uint32_t gpr, const uint8_t* sel = nullptr) {
        Export e;
        e.type = type, e.base = base, e.gpr = gpr;
        for (uint32_t c = 0; c < 4; ++c) e.sel[c] = sel ? sel[c] : static_cast<uint8_t>(c);
        exports_.push(e);
    }
    // Multisampled layered targets, drawn a layer per pass: vertices of other layers get a position every clip
    // plane rejects (w -1); layers past the count go with pass 0, the first layer, as SLICE_START past SLICE_MAX
    uint32_t layer_cull(uint32_t layer, uint32_t pos) {
        const uint32_t g = scratch(), t = scratch(), p = scratch();
        isa::Fetch f;
        f.resource = o_.layer_pass, f.fetch_type = 2, f.dst = static_cast<uint8_t>(g);
        f.format = 34, f.num_format = 1; // FMT_32_32_32_32 integer: pass, layers
        p_.fetch(f, true);
        o2(isa::kSetEInt, R{t, 0}, isa::gpr(layer, 0), isa::gpr(g, 0));
        o2(isa::kSetGeUint, R{t, 1}, isa::gpr(layer, 0), isa::gpr(g, 1));
        o2(isa::kSetEInt, R{t, 2}, isa::gpr(g, 0), isa::zero());
        o2(isa::kAndInt, R{t, 1}, isa::gpr(t, 1), isa::gpr(t, 2));
        o2(isa::kOrInt, R{t, 0}, isa::gpr(t, 0), isa::gpr(t, 1));
        static constexpr uint32_t kCulled[4] = {0, 0, 0, 0xbf800000u};
        for (uint32_t c = 0; c < 4; ++c) o3(isa::kCndEInt, R{p, c}, isa::gpr(t, 0), imm(kCulled[c]), isa::gpr(pos, c));
        return p;
    }

    const char* exports() {
        static constexpr uint8_t kX[4] = {0, 7, 7, 7}, kMasked[4] = {7, 7, 7, 7}, kZero1[4] = {4, 4, 4, 5};
        // a NOP carries END_OF_PROGRAM, which ALU clause instructions have no bit for
        if (gs_) return p_.cf(isa::kCfNop), nullptr; // its vertices went to the ring at each Emit
        if (es_) { // the vertex to its ESGS ring item, vec4 k at dword 4k
            for (uint32_t k = 0; k < o_.nes_ring; ++k)
                for (uint32_t o = 0; o < m_.outputs.size(); ++o)
                    if (m_.outputs[o].sem == o_.es_ring[k].sem && m_.outputs[o].index == o_.es_ring[k].index)
                        p_.mem_ring(4 * k, out_base_ + o);
            return p_.cf(isa::kCfNop), nullptr;
        }
        if (cs_) { // VS-stage scatter dispatch: dummy position and parameter exports (primitives killed in SX)
            static constexpr uint8_t kZero[4] = {4, 4, 4, 4};
            add_export(isa::Export::kPos, 60, 0, kZero);
            add_export(isa::Export::kParam, 0, 0, kZero1);
            info_.params.push(0);
        } else if (vs_) {
            for (uint32_t k = 0; k < o_.nso; ++k) {
                const StreamOut& so = o_.so[k];
                int32_t at = -1;
                for (uint32_t o = 0; o < m_.outputs.size(); ++o)
                    if (m_.outputs[o].sem == so.sem && m_.outputs[o].index == so.index) at = static_cast<int32_t>(o);
                if (at < 0 || so.first + so.count > 4 || !so.count || so.buffer > 3)
                    return "stream output of an output the shader lacks";
                const uint32_t gpr = out_base_ + static_cast<uint32_t>(at);
                if (so.dword >= so.first) {
                    p_.mem_stream(so.buffer, so.dword - so.first, so.first + so.count, gpr, ((1u << so.count) - 1u) << so.first);
                    continue;
                }
                // ARRAY_BASE would be negative: the components move down to x of a scratch register
                for (uint32_t c = 0; c < so.count; ++c) p_.mov(scratch_base_, c, isa::gpr(gpr, so.first + c));
                p_.mem_stream(so.buffer, so.dword, so.count, scratch_base_, (1u << so.count) - 1u);
            }
            if (o_.point_grid) point_grid(); // after the stream outputs, which take the shader's values
            int32_t pos = -1;
            for (uint32_t o = 0; o < m_.outputs.size(); ++o)
                if (m_.outputs[o].sem == Sem::kPosition) pos = static_cast<int32_t>(o);
            static constexpr uint8_t kZero[4] = {4, 4, 4, 4};
            uint32_t pos_gpr = out_base_ + static_cast<uint32_t>(pos);
            for (uint32_t o = 0; o < m_.outputs.size() && o_.layer_pass && pos >= 0; ++o)
                if (m_.outputs[o].sem == Sem::kLayer) pos_gpr = layer_cull(out_base_ + o, pos_gpr);
            if (pos >= 0) add_export(isa::Export::kPos, 60, pos_gpr);
            else add_export(isa::Export::kPos, 60, 0, kZero);
            // The vectors after the position in the order of PA_CL_VS_OUT_CNTL: MISC, CCDIST0, CCDIST1, numbered as
            // exported (UNVERIFIED in AMD documents, Mesa r600_shader.c next_pos_base)
            uint32_t next = 61;
            int32_t psize = -1, layer = -1;
            for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
                if (m_.outputs[o].sem == Sem::kPointSize) psize = static_cast<int32_t>(o);
                if (m_.outputs[o].sem == Sem::kLayer) layer = static_cast<int32_t>(o);
            }
            if (info_.edge_flag) { // the size in x, the edge flag in y (Mesa sfn_shader_vs.cpp:199: an integer), the layer in z
                const uint32_t g = scratch();
                uint8_t sel[4] = {7, 1, 7, 7};
                if (psize >= 0) p_.mov(g, 0, isa::gpr(out_base_ + static_cast<uint32_t>(psize), 0)), sel[0] = 0;
                p_.mov(g, 1, isa::gpr(edge_, 0));
                if (layer >= 0) p_.mov(g, 2, isa::gpr(out_base_ + static_cast<uint32_t>(layer), 0)), sel[2] = 2;
                add_export(isa::Export::kPos, next++, g, sel);
            } else if (psize >= 0 && layer >= 0) { // one MISC vector: the size in x, the layer in z
                const uint32_t g = scratch();
                p_.mov(g, 0, isa::gpr(out_base_ + static_cast<uint32_t>(psize), 0));
                p_.mov(g, 2, isa::gpr(out_base_ + static_cast<uint32_t>(layer), 0));
                static constexpr uint8_t kXz[4] = {0, 7, 2, 7};
                add_export(isa::Export::kPos, next++, g, kXz);
            } else if (psize >= 0) {
                add_export(isa::Export::kPos, next++, out_base_ + static_cast<uint32_t>(psize), kX);
            } else if (layer >= 0) {
                static constexpr uint8_t kZ[4] = {7, 7, 0, 7};
                add_export(isa::Export::kPos, next++, out_base_ + static_cast<uint32_t>(layer), kZ);
            }
            for (uint32_t k = 0; k < info_.clip_vecs; ++k) {
                int32_t at = -1;
                for (uint32_t o = 0; o < m_.outputs.size(); ++o)
                    if (m_.outputs[o].sem == Sem::kClipDist && m_.outputs[o].index == k) at = static_cast<int32_t>(o);
                if (at >= 0) add_export(isa::Export::kPos, next++, out_base_ + static_cast<uint32_t>(at));
                else add_export(isa::Export::kPos, next++, 0, kZero);
            }
            for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
                const S::Io& io = m_.outputs[o];
                const uint8_t sem = spi_semantic(io.sem, io.index);
                if (!sem) continue;
                add_export(isa::Export::kParam, static_cast<uint32_t>(info_.params.size()), out_base_ + o);
                info_.params.push(sem);
            }
            if (o_.prim_id) {
                static constexpr uint8_t kId[4] = {0, 4, 4, 4};
                add_export(isa::Export::kParam, static_cast<uint32_t>(info_.params.size()), pid_, kId);
                info_.params.push(spi_semantic(Sem::kPrimitiveId, 0));
            }
            if (info_.params.empty()) { // the SPI takes at least one parameter
                add_export(isa::Export::kParam, 0, 0, kZero1);
                info_.params.push(0);
            }
        } else {
            for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
                const S::Io& io = m_.outputs[o];
                if (io.sem == Sem::kColor1) { // the second source of dual source blending, as colour 1
                    add_export(isa::Export::kPixel, 1, out_base_ + o);
                    if (info_.color_exports < 2) info_.color_exports = 2;
                    continue;
                }
                if (io.sem != Sem::kColor) continue;
                if (io.index == 0 && m_.color0_all) {
                    for (uint32_t t = 0; t < o_.color_targets && t < 8; ++t) add_export(isa::Export::kPixel, t, out_base_ + o);
                    if (o_.color_targets > info_.color_exports) info_.color_exports = o_.color_targets;
                } else {
                    add_export(isa::Export::kPixel, io.index, out_base_ + o);
                    if (io.index + 1u > info_.color_exports) info_.color_exports = io.index + 1u;
                }
            }
            // EXPORT_MODE counts the colour exports: targets the shader leaves alone get a masked one
            for (uint32_t t = 0; t < info_.color_exports; ++t) {
                bool have = false;
                for (const auto& x : exports_) have = have || (x.type == isa::Export::kPixel && x.base == t);
                if (!have) add_export(isa::Export::kPixel, t, 0, kMasked);
            }
            int32_t zout = -1, c0 = -1;
            for (uint32_t o = 0; o < m_.outputs.size(); ++o) {
                if (m_.outputs[o].sem == Sem::kDepth) zout = static_cast<int32_t>(o);
                if (m_.outputs[o].sem == Sem::kColor && m_.outputs[o].index == 0) c0 = static_cast<int32_t>(o);
            }
            // alpha to coverage before alpha to one: the original alpha in the Z export's alpha ("Use Z (2nd) Export
            // Alpha Channel to Generate Alpha to Mask", DB_SHADER_CONTROL COVERAGE_TO_MASK_ENABLE)
            if (o_.alpha_coverage && c0 >= 0) {
                info_.coverage = true;
                const uint32_t g = scratch();
                if (zout >= 0) p_.mov(g, 0, isa::gpr(out_base_ + static_cast<uint32_t>(zout), 0));
                p_.mov(g, 3, isa::gpr(out_base_ + static_cast<uint32_t>(c0), 3));
                static constexpr uint8_t kZw[4] = {0, 7, 7, 3}, kW[4] = {7, 7, 7, 3};
                add_export(isa::Export::kPixel, 61, g, zout >= 0 ? kZw : kW);
            } else if (zout >= 0) {
                add_export(isa::Export::kPixel, 61, out_base_ + static_cast<uint32_t>(zout), kX);
            }
            if (exports_.empty()) add_export(isa::Export::kPixel, 0, 0, kMasked);
            if (o_.alpha_one)
                for (Export& x : exports_)
                    if (x.base < 8 && x.sel[3] == 3) x.sel[3] = 5; // SEL_1
        }
        for (uint32_t i = 0; i < exports_.size(); ++i) {
            bool last = true;
            for (uint32_t k = i + 1; k < exports_.size(); ++k)
                if (exports_[k].type == exports_[i].type) last = false;
            p_.exp(exports_[i].type, exports_[i].base, exports_[i].gpr, 1, exports_[i].sel, last);
        }
        return nullptr;
    }
};

} // namespace

const char* compile(const S::Module& in, const CompileOptions& o, isa::Program& p, ShaderInfo& info) {
    S::Module m;
    const char* e = nullptr;
    if (in.stage == S::Stage::kGeometry && in.gs_invocations > 1) { // no GS instancing: a loop over the invocations
        if ((e = S::lower_gs_invocations(in, m))) return e;
    } else if (!m.copy_header(in) || !m.code.copy_from(in.code)) {
        return "out of memory";
    }
    if (!S::compact_temps(m, nullptr, &e)) return e ? e : "temp packing failed";
    Compiler c(m, o, p, info);
    return c.run();
}

bool gs_ring_inputs(const S::Module& gs, gpu::Vec<RingSlot>& out) {
    out.clear();
    for (const S::Io& io : gs.inputs)
        if (io.sem != Sem::kPrimitiveId && io.sem != Sem::kInvocationId && !out.push(RingSlot{io.sem, io.index})) return false;
    return true;
}

bool copy_module(const S::Module& gs, S::Module& out) {
    out = S::Module{};
    out.stage = S::Stage::kVertex;
    for (uint32_t k = 0; k < gs.outputs.size(); ++k) {
        S::Io in;
        in.sem = Sem::kGeneric, in.index = static_cast<uint8_t>(k);
        S::Inst mov;
        mov.op = Op::kMov, mov.dst.file = File::kOutput, mov.dst.index = k, mov.src[0] = S::isrc(k);
        if (!out.inputs.push(in) || !out.outputs.push(gs.outputs[k]) || !out.code.push(mov)) return false;
    }
    S::Inst ret;
    ret.op = Op::kRet;
    return out.code.push(ret);
}

} // namespace fb::r600
