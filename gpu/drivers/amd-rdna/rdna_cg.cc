// AMD RDNA wave32 code generation for the shared shader IR
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-rdna/rdna_isa.h"
#include "drivers/amd-rdna/rdna_vertex.h"

namespace fb::rdna {
namespace {

namespace S = gpu::shader;
using S::Op;
using namespace isa;

// v0..2 = local ID (VS: v0 = vertex record), v3..6 = a pending destination, v7..9 = sources, v10..15 =
// instruction temporaries. Commit the entire write mask after all source reads:
// r.xy = r.yx and loads indexed by their own destination must work in place.
constexpr uint32_t D = 3, A = 7, B = 8, C = 9, T = 10, Addr = 11, FirstTemp = 16;

// s11 is scratch, s12..15 hold the V#, s16 saves EXEC around single instructions.
// Each control construct has a reconvergence mask, loops also have an iteration mask.
// Pixel shaders keep image and sampler descriptors from s88 on.
constexpr uint32_t Save = 16, StackTop = 88;
struct Block {
    bool loop;
    size_t start;
    uint32_t saved;
};

struct Compiler : Encoder {
    const S::Module& ir;
    gpu::Vec<Block> stack;
    uint32_t uniform_binding = S::kNoRel;
    FragmentIo* io = nullptr;
    uint32_t live = 0;
    const char* why = nullptr;
    bool instance_id = false;
    bool wqm_mode = false;

    Compiler(Isa isa, const S::Module& m, gpu::Vec<uint32_t>& out) : Encoder{isa, out}, ir(m) {}

    uint32_t first_temp = FirstTemp;
    uint32_t temp(uint32_t reg, uint32_t lane) const { return first_temp + reg * 4 + lane; }
    uint32_t vs_input(uint32_t i) const { return temp(ir.temps + i, 0); }
    uint32_t vs_output(uint32_t i) const { return vs_input(static_cast<uint32_t>(ir.inputs.size()) + i); }
    uint32_t tex_ops() const { return vs_output(static_cast<uint32_t>(ir.outputs.size())); }

    // Record of an instance rate attribute: the instance index / divisor in Addr.
    uint32_t instance_record(uint32_t divisor) {
        instance_id = true;
        const uint32_t x = instance_vgpr(gfx11());
        if (divisor == 1) return x;
        uint32_t l = 0;
        while ((1ull << l) < divisor) ++l;
        if (!(divisor & (divisor - 1))) {
            v2_imm(UShr, Addr, l, x);
            return Addr;
        }
        // Round-up multiply: q = (t + ((x - t) >> 1)) >> (l - 1), t = mulhi(x, m)
        const auto m = static_cast<uint32_t>(((1ull << 32) * ((1ull << l) - divisor)) / divisor + 1);
        mul_hi_imm(T, m, x);
        v2(ISub, Addr, v(x), T);
        v2_imm(UShr, Addr, 1, Addr);
        v2(IAdd, Addr, v(T), Addr);
        if (l > 1) v2_imm(UShr, Addr, l - 1, Addr);
        return Addr;
    }

    // One typed V# per bound input (vertex_descriptor): the hardware converts the
    // format and supplies (0,0,0,1) for absent components. An unbound input is a
    // raw current value.
    bool fetch_inputs(const gpu::pipe::State& st) {
        for (uint32_t i = 0; i < ir.inputs.size(); ++i) {
            const auto& in = ir.inputs[i];
            const uint32_t dst = vs_input(i);
            if (in.sem == S::Sem::kVertexId) {
                // The record number plus the draw's base, a dword after the V# table.
                word(0xf4000300u); // S_LOAD_DWORD s12, s[0:1]
                word((gfx11() ? 0xf8000000u : 0xfa000000u) | static_cast<uint32_t>(ir.inputs.size()) * 16u);
                wait_lgkm();
                v2(IAdd, dst, 12, 0);
                for (uint32_t c = 1; c < 4; ++c) copy(dst + c, dst);
                continue;
            }
            if (in.sem == S::Sem::kInstanceId) {
                // Zero-based; the draw programs the VGPR count (DrawState::instance_id).
                instance_id = true;
                for (uint32_t c = 0; c < 4; ++c) copy(dst + c, instance_vgpr(gfx11()));
                continue;
            }
            if (in.sem != S::Sem::kGeneric || in.index >= gpu::pipe::kMaxAttribs) return fail("vertex input semantic");
            const gpu::pipe::Attrib* attr = nullptr;
            for (uint32_t a = 0; a < st.nattrib; ++a)
                if (st.attrib[a].location == in.index) attr = &st.attrib[a];
            if (attr && attr->slot >= gpu::pipe::kMaxVertexBuffers) return fail("vertex buffer");
            const uint32_t divisor = attr ? st.vb[attr->slot].divisor : 0;
            const uint32_t record = divisor ? instance_record(divisor) : 0;
            descriptor(false, i);
            if (attr) {
                // BUFFER_LOAD_FORMAT_XYZW IDXEN, GLC, DLC
                word(gfx11() ? 0xe00c6000u : 0xe00ce000u);
                word((gfx11() ? 0x80830000u : 0x80030000u) | dst << 8 | record); // s[12:15], SOFFSET = 0
            } else {
                imm(Addr, 0);
                // BUFFER_LOAD_DWORDX4 / B128 OFFEN, GLC, DLC
                word(gfx11() ? 0xe05c6000u : 0xe038d000u);
                word((gfx11() ? 0x80430000u : 0x80030000u) | dst << 8 | Addr);
            }
            wait_vm();
        }
        return ok;
    }

    uint32_t sbuf_sgpr() const {
        return ir.stage == S::Stage::kCompute ? 0u : ir.stage == S::Stage::kVertex ? 8u : 6u;
    }

    // Exports the outputs listed in params as PARAM0.., kUnlinked as filler.
    static constexpr uint8_t kUnlinked = 0xff;
    bool vertex(const gpu::pipe::State& st, uint32_t pos, const uint8_t* params, uint32_t count,
                uint32_t pos1 = 0, uint32_t pos2 = 0) {
        // Unlike a compute return, every VS return must reach the exports
        // with its accumulated outputs. Preserve the original live lanes.
        if (gfx11()) ngg_begin(!ir.sbufs.empty(), !ir.samplers.empty());
        else {
            if (!ir.sbufs.empty()) word(0xbe800104u | 8u << 16); // S_MOV_B64 s[8:9], s[4:5]
            if (!ir.samplers.empty()) word(0xbe800106u | 10u << 16); // S_MOV_B64 s[10:11], s[6:7]
            smov(4, kExec);
        }
        if (!fetch_inputs(st)) return false;
        // Keep a single uniform V# live across control flow and loops when no SSBOs clobber s[12:15].
        if (ir.cbufs.size() == 1 && ir.sbufs.empty()) {
            uniform_binding = ir.cbufs[0].binding;
            if (uniform_binding >= gpu::pipe::kMaxCbufs) return false;
            descriptor(true, uniform_binding);
        }
        for (uint32_t r = vs_output(0); r < vs_output(ir.outputs.size()); ++r) imm(r, 0);
        if (!run()) return false;
        // Unlinked slots repeat the position, the PS reads DEFAULT_VAL there.
        uint32_t regs[32];
        const uint32_t filler = vs_output(pos);
        if (count > 32) return false;
        for (uint32_t n = 0; n < count; ++n) regs[n] = params[n] == kUnlinked ? filler : vs_output(params[n]);
        if (gfx11()) {
            ngg_end(vs_output(pos), regs, count, T, pos1, pos2);
            return ok;
        }
        smov(kExec, 4);
        export4(12, vs_output(pos), !pos1 && !pos2); // POS0
        if (pos1) export4(13, pos1, !pos2);
        if (pos2) export4(14, pos2, true);
        for (uint32_t n = 0; n < count; ++n) export4(32 + n, regs[n]);
        if (!count) export4(32, filler); // VS_EXPORT_COUNT covers at least one parameter
        end();
        return ok;
    }

    // Helper lanes run in whole quads. Discarded lanes leave the live mask and
    // every reconvergence mask, returned lanes only the latter.
    bool fragment(bool wqm, uint32_t bary) {
        // GFX11 parameter loads also need whole quads.
        wqm_mode = wqm;
        smov(live, kExec);
        if (wqm || gfx11()) word(gfx11() ? 0xbefe1c7eu : 0xbefe097eu); // S_WQM_B32 EXEC
        if (!io->inputs(*this, ir, vs_input(0), bary)) return false;
        if (ir.cbufs.size() == 1 && ir.sbufs.empty()) {
            uniform_binding = ir.cbufs[0].binding;
            if (uniform_binding >= gpu::pipe::kMaxCbufs) return false;
            descriptor(true, uniform_binding);
        }
        for (uint32_t r = vs_output(0); r < tex_ops(); ++r) imm(r, 0);
        if (!run()) return false;
        smov(kExec, live);
        if (!io->exports(*this, ir, vs_output(0))) return false;
        end();
        return ok;
    }

    void derivative(bool y, uint32_t dst) { quad_diff(dst, A, T, y); }

    void local_index(uint32_t dst) {
        imm(dst, ir.local_size[1]);
        mul_lo(dst, v(dst), 2);
        v2(IAdd, dst, v(dst), 1);
        imm(T, ir.local_size[0]);
        mul_lo(dst, v(T), dst);
        v2(IAdd, dst, v(dst), 0);
    }

    void prologue() {
        if (ir.stage == S::Stage::kCompute && !ir.samplers.empty()) smov(7, 12); // save TGID.z before V# uses s[12:15]
        if (gfx11() && ir.stage == S::Stage::kCompute) { // 10 bits per dimension, unpack before overwriting X
            for (uint32_t c = 2; c; --c) {
                v2(UShr, c, kZero + 10 * c, 0);
                v2_imm(And, c, 1023, c);
            }
            v2_imm(And, 0, 1023, 0);
        }
        // Match initially zeroed IR temps and workgroup memory in gpu::sw.
        for (uint32_t r = first_temp; r < temp(ir.temps, 0); ++r) imm(r, 0);
        if (!ir.shared_bytes) return;
        local_index(A);
        v2(Shl, A, kZero + 2, A);
        imm(B, 0);
        smov(Save, kExec);
        const size_t start = code.size();
        cmp_imm(UGt, ir.shared_bytes, A);
        narrow();
        ds(Op::kStS, {}, A, 0, B, 0);
        v2_imm(IAdd, A, ir.local_size[0] * ir.local_size[1] * ir.local_size[2] * 4, A);
        repeat(start);
        smov(kExec, Save);
        barrier();
    }

    uint32_t tgid_sgpr(uint32_t c) const {
        return ir.samplers.empty() ? 8u + c : (c == 2 ? 7u : 10u + c);
    }

    void input(uint32_t dst, S::Sem sem, uint32_t c) {
        if (c == 3 || (sem == S::Sem::kLocalIndex && c)) return imm(dst, 0);
        switch (sem) {
        case S::Sem::kLocalId: copy(dst, c); break;
        case S::Sem::kGroupId: v1(Mov, dst, tgid_sgpr(c)); break;
        case S::Sem::kNumGroups: v1(Mov, dst, 4 + c); break;
        case S::Sem::kGlobalId:
            imm(dst, ir.local_size[c]);
            mul_lo(dst, tgid_sgpr(c), dst);
            v2(IAdd, dst, v(dst), c);
            break;
        case S::Sem::kLocalIndex: local_index(dst); break;
        default: ok = false; break;
        }
    }

    void constant(uint32_t dst, const S::Src& s, uint32_t c) {
        if (s.buf >= gpu::pipe::kMaxCbufs) {
            ok = false;
            return;
        }
        if (s.buf != uniform_binding) descriptor(true, s.buf);
        if (s.rel == S::kNoRel) {
            imm(dst, s.index * 16 + 4 * c);
        } else {
            // Limit the index before scaling. A negative or oversized index
            // must never wrap back into the constant buffer.
            uint32_t count = 0;
            for (const auto& cb : ir.cbufs)
                if (cb.binding == s.buf) count = cb.vec4s;
            imm(dst, s.index);
            v2(IAdd, dst, v(dst), temp(s.rel, s.rel_comp));
            cmp_imm(UGt, count, dst);
            v2(Shl, dst, kZero + 4, dst);
            v2(IAdd, dst, kZero + 4 * c, dst);
            v2(Select, dst, 196, dst); // invalid -> -4, outside all pipe constant buffers
        }
        buffer(Op::kLdG, {}, dst, dst);
    }

    // Indexed private arrays fit in the same VGPR file as direct temporaries.
    // An out-of-array index selects no element, even if another array is adjacent.
    template <class Body> void indexed(uint32_t base, uint32_t rel, Body body) {
        for (const auto& a : ir.arrays) {
            if (base < a.first || base - a.first >= a.len) continue;
            for (uint32_t r = a.first; r < a.first + a.len; ++r) {
                cmp_imm(IEq, r - base, rel);
                body(r);
            }
            return;
        }
        ok = false;
    }

    void commit(const S::Dst& d) {
        if (d.file == S::File::kOutput) {
            for (uint32_t c = 0; c < 4; ++c)
                if (d.mask >> c & 1u) copy(vs_output(d.index) + c, D + c);
            return;
        }
        if (d.rel == S::kNoRel) {
            for (uint32_t c = 0; c < 4; ++c)
                if (d.mask >> c & 1u) copy(temp(d.index, c), D + c);
            return;
        }
        copy(A, temp(d.rel, d.rel_comp));
        indexed(d.index, A, [&](uint32_t r) {
            for (uint32_t c = 0; c < 4; ++c)
                if (d.mask >> c & 1u) v2(Select, temp(r, c), v(temp(r, c)), D + c);
        });
    }

    void src(uint32_t dst, const S::Src& s, uint8_t lane, bool mods = false) {
        const uint32_t c = S::swz_comp(s.swizzle, lane);
        switch (s.file) {
        case S::File::kInput:
            if (ir.stage == S::Stage::kVertex || ir.stage == S::Stage::kFragment) copy(dst, vs_input(s.index) + c);
            else input(dst, ir.inputs[s.index].sem, c);
            break;
        case S::File::kOutput: copy(dst, vs_output(s.index) + c); break;
        case S::File::kImm: imm(dst, ir.imm[4 * s.index + c]); break;
        case S::File::kTemp:
            if (s.rel == S::kNoRel) copy(dst, temp(s.index, c));
            else {
                imm(dst, 0);
                indexed(s.index, temp(s.rel, s.rel_comp), [&](uint32_t r) { v2(Select, dst, v(dst), temp(r, c)); });
            }
            break;
        case S::File::kConst: constant(dst, s, c); break;
        default: ok = false; break;
        }
        if (mods && s.abs) v2_imm(And, dst, 0x7fffffffu, dst);
        if (mods && s.neg) v2_imm(Xor, dst, 0x80000000u, dst);
    }

    void memory(const S::Inst& i) {
        const bool global = i.op == Op::kLdG || i.op == Op::kStG || i.op == Op::kAtomG;
        const bool atom = i.op == Op::kAtomG || i.op == Op::kAtomS;
        const bool store = i.op == Op::kStG || i.op == Op::kStS;
        if ((global && i.unit >= gpu::pipe::kMaxStorageBufs) ||
            (!global && (ir.stage != S::Stage::kCompute || (!atom && !store && i.op != Op::kLdS))) ||
            (atom && i.dst.mask != 1)) {
            ok = false;
            return;
        }
        src(A, i.src[0], 0);
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(i.dst.mask >> c & 1u)) continue;
            if (store || atom) src(B, i.src[1], c);
            const bool cas = atom && i.atom == S::AtomOp::kCmpXchg;
            if (cas) src(C, i.src[2], 0);
            if (global) descriptor_from(sbuf_sgpr(), i.unit);
            // Compute the address as a u32, as gpu::sw does. Restrict EXEC per
            // dword, including atomics. Invalid lanes retain their zero result.
            if (!store) imm(D + c, 0);
            v2(IAdd, Addr, kZero + 4 * c, A);
            v2(And, T, kZero + 3, Addr);
            cmp(IEq, kZero, T);
            mask(Save);
            if (global) cmp(UGt, 14, Addr); // V#.NUM_RECORDS
            else cmp_imm(UGt, ir.shared_bytes, Addr);
            narrow();
            if (ir.stage == S::Stage::kFragment && (store || atom))
                word((gfx11() ? 0x8b7e007eu : 0x877e007eu) | (live << 8)); // S_AND_B32 EXEC, EXEC, live (skip helper lanes)
            if (global) {
                buffer(i.op, i.atom, Addr, store || atom ? B : D + c);
                if (atom) copy(D, B);
            } else {
                ds(i.op, i.atom, Addr, store ? 0 : D + c, store || atom ? B : 0, cas ? C : 0);
            }
            smov(kExec, Save);
        }
    }

    void control(const S::Inst& i) {
        const Op op = i.op;
        if (op == Op::kIf || op == Op::kLoop) {
            const uint32_t saved = stack.empty() ? Save + 1 : stack.back().saved + (stack.back().loop ? 2 : 1);
            // The GFX11 VS keeps its attribute ring descriptor above StackTop.
            if (saved + (op == Op::kLoop ? 1u : 0u) >= StackTop) {
                ok = false;
                return;
            }
            if (op == Op::kLoop) {
                smov(saved, kExec);
                smov(saved + 1, kExec);
            } else {
                src(A, i.src[0], 0);
                cmp(INe, kZero, A);
                mask(saved);
            }
            if (!stack.push({op == Op::kLoop, code.size(), saved})) ok = false;
        } else if (op == Op::kElse) {
            and_not(kExec, stack.back().saved, kExec);
        } else if (op == Op::kEndIf || op == Op::kEndLoop) {
            const Block& b = stack.back();
            if (b.loop) {
                smov(kExec, b.saved + 1);
                repeat(b.start);
            }
            smov(kExec, b.saved);
            stack.pop();
        } else if (op == Op::kRet || op == Op::kCont || op == Op::kBreak) {
            // A return never reconverges. Continue rejoins at the loop back
            // edge, break at loop exit. Remove lanes from intervening IFs.
            for (size_t n = stack.size(); n; --n) {
                const Block& b = stack[n - 1];
                if (b.loop) {
                    if (op != Op::kCont) and_not(b.saved + 1, b.saved + 1, kExec);
                    if (op != Op::kRet) break;
                }
                and_not(b.saved, b.saved, kExec);
            }
            smov(kExec, kZero);
        } else if (op == Op::kKill && io) {
            if (i.src[0].file == S::File::kNone) smov(11, kExec);
            else {
                src(A, i.src[0], 0);
                cmp(INe, kZero, A);
                word(gfx11() ? 0x8b0b6a7eu : 0x870b6a7eu); // S_AND_B32 s11, exec_lo, vcc_lo
            }
            and_not(live, live, 11);
            if (!wqm_mode) {
                for (size_t n = stack.size(); n; --n) {
                    const Block& b = stack[n - 1];
                    if (b.loop) and_not(b.saved + 1, b.saved + 1, 11);
                    and_not(b.saved, b.saved, 11);
                }
                and_not(kExec, kExec, 11);
            }
        } else if (op == Op::kBarrier) {
            // All loads and stores have already been waited on. Only the
            // execution barrier still needs a workgroup rendezvous.
            barrier();
        } else if (op == Op::kMemBar) {
            // Satisfied by the per-instruction waits and L0/L1 bypass on
            // every load (RDNA 2 ISA section 8.1.10).
            return;
        } else if (op != Op::kNop) ok = false;
    }

    void absolute(uint32_t x) {
        v2(ISub, T, kZero, x);
        v2(IMax, x, v(T), x);
    }

    void float_divide(uint32_t dst) {
        // V_DIV_SCALE avoids underflow during refinement. Preserve the second
        // scale's VCC through V_DIV_FMAS, then fix up zeros, infinities and NaNs
        // with the original operands (RDNA 2 ISA, VOP3 division instructions).
        constexpr uint32_t den = 10, r = 11, num = 12, q = 13, e = 14;
        scale(den, 11, B, B, A);
        v1(Rcp, r, v(den));
        fma(e, den, r, 242, true); // 1 - den * r
        fma(r, e, r, v(r));
        scale(num, kVcc, A, B, A);
        v2(Mul, q, v(num), r);
        fma(e, den, q, v(num), true);
        fma(q, e, r, v(q));
        fma(e, den, q, v(num), true);
        finish_div(dst, e, r, q, B, A);
    }

    void divide(Op op, uint32_t dst) {
        // Integer restoring division, one dividend bit per iteration. Avoid a
        // float estimate losing low quotient bits for large 32-bit operands.
        constexpr uint32_t Q = 12, R = 13, Sign = 14;
        const bool mod = op == Op::kUMod || op == Op::kIMod;
        const bool sign = op == Op::kIDiv || op == Op::kIMod;
        if (sign) {
            if (mod) copy(Sign, A);
            else v2(Xor, Sign, v(A), B);
            absolute(A);
            absolute(B);
        }
        copy(Q, A);
        imm(R, 0);
        smov(11, kZero + 32);
        const size_t start = code.size();
        v2(UShr, T, kZero + 31, Q);
        v2(Shl, R, kOne, R);
        v2(Or, R, v(T), R);
        v2(Shl, Q, kOne, Q);
        cmp(UGe, v(R), B);
        v2(ISub, T, v(R), B);
        v2(Select, R, v(R), T);
        v2(IAdd, T, kOne, Q);
        v2(Select, Q, v(Q), T);
        count_down(start);
        const uint32_t r = mod ? R : Q;
        if (sign) {
            cmp(IGt, kZero, Sign);
            v2(ISub, T, kZero, r);
            v2(Select, r, v(r), T);
        }
        cmp(INe, kZero, B);
        v2(Select, dst, kZero, r);
    }

    void compare(Cmp op, uint32_t dst) {
        cmp(op, v(A), B);
        v1(Mov, dst, kMinusOne);
        v2(Select, dst, kZero, dst);
    }

    void component(Op op, uint32_t dst) {
        switch (op) {
        case Op::kMov: copy(dst, A); break;
        case Op::kSel:
            cmp(INe, kZero, A);
            v2(Select, dst, v(C), B);
            break;
        case Op::kMin:
        case Op::kMax:
            // Equal signed zeros pick A. A NaN in A picks B.
            cmp(op == Op::kMin ? FGt : FLt, v(A), B);
            v2(Select, dst, v(A), B);
            cmp(FNe, v(A), A);
            v2(Select, dst, v(dst), B);
            break;
        case Op::kDiv: float_divide(dst); break;
        case Op::kPow:
            v1(Log, T, v(A));
            v2(Mul, T, v(T), B);
            v1(Exp, dst, v(T));
            break;
        case Op::kSin:
        case Op::kCos:
            v2(Mul, T, 248, A); // radians to turns
            v1(op == Op::kSin ? Sin : Cos, dst, v(T));
            break;
        case Op::kRcp: v1(Rcp, dst, v(A)); break;
        case Op::kRsq: v1(Rsq, dst, v(A)); break;
        case Op::kSqrt: v1(Sqrt, dst, v(A)); break;
        case Op::kExp2: v1(Exp, dst, v(A)); break;
        case Op::kLog2: v1(Log, dst, v(A)); break;
        case Op::kFloor: v1(Floor, dst, v(A)); break;
        case Op::kCeil: v1(Ceil, dst, v(A)); break;
        case Op::kTrunc: v1(Trunc, dst, v(A)); break;
        case Op::kRound: v1(Round, dst, v(A)); break;
        case Op::kFract:
            v1(Floor, T, v(A));
            v2(Sub, dst, v(A), T);
            break;
        case Op::kSign:
            cmp(FLt, kZero, A);
            v1(Mov, dst, 242); // 1.0
            v2(Select, dst, kZero, dst);
            cmp(FGt, kZero, A);
            v1(Mov, T, 243); // -1.0
            v2(Select, dst, v(dst), T);
            break;
        case Op::kSlt: compare(FLt, dst); break;
        case Op::kSle: compare(FLe, dst); break;
        case Op::kSeq: compare(FEq, dst); break;
        case Op::kSne: compare(FNe, dst); break;
        case Op::kSge: compare(FGe, dst); break;
        case Op::kSgt: compare(FGt, dst); break;
        case Op::kIAdd: v2(IAdd, dst, v(A), B); break;
        case Op::kISub: v2(ISub, dst, v(A), B); break;
        case Op::kIMul: mul_lo(dst, v(A), B); break;
        case Op::kINeg: v2(ISub, dst, kZero, A); break;
        case Op::kIAbs: absolute(A); copy(dst, A); break;
        case Op::kIMin: v2(IMin, dst, v(A), B); break;
        case Op::kIMax: v2(IMax, dst, v(A), B); break;
        case Op::kUMin: v2(UMin, dst, v(A), B); break;
        case Op::kUMax: v2(UMax, dst, v(A), B); break;
        case Op::kIDiv: case Op::kUDiv: case Op::kIMod: case Op::kUMod: divide(op, dst); break;
        case Op::kShl: v2(Shl, dst, v(B), A); break;
        case Op::kIShr: v2(IShr, dst, v(B), A); break;
        case Op::kUShr: v2(UShr, dst, v(B), A); break;
        case Op::kAnd: v2(And, dst, v(A), B); break;
        case Op::kOr: v2(Or, dst, v(A), B); break;
        case Op::kXor: v2(Xor, dst, v(A), B); break;
        case Op::kNot: v1(Not, dst, v(A)); break;
        case Op::kILt: compare(ILt, dst); break;
        case Op::kIGe: compare(IGe, dst); break;
        case Op::kIEq: compare(IEq, dst); break;
        case Op::kINe: compare(INe, dst); break;
        case Op::kULt: compare(ULt, dst); break;
        case Op::kUGe: compare(UGe, dst); break;
        case Op::kI2F: v1(I2F, dst, v(A)); break;
        case Op::kU2F: v1(U2F, dst, v(A)); break;
        case Op::kF2I: v1(F2I, dst, v(A)); break;
        case Op::kF2U: v1(F2U, dst, v(A)); break;
        case Op::kVoteAny:
            cmp(INe, kZero, A);
            vote_any(dst);
            break;
        case Op::kDdx:
        case Op::kDdy:
            if (!io) ok = false;
            else derivative(op == Op::kDdy, dst);
            break;
        default: ok = false; break;
        }
    }

    // Plain graphics operands already live in VGPRs. Read them directly,
    // retaining the pending D vector until all lanes (including swizzles)
    // are finished. Modified and indirect operands still need scratch.
    uint32_t float_operand(uint32_t scratch, const S::Src& s, uint8_t lane) {
        if (target == Isa::kGfx103 && ir.stage != S::Stage::kCompute && !s.neg && !s.abs && s.rel == S::kNoRel) {
            const uint32_t c = S::swz_comp(s.swizzle, lane);
            if (s.file == S::File::kTemp) return temp(s.index, c);
            if (s.file == S::File::kInput) return vs_input(s.index) + c;
            if (s.file == S::File::kOutput) return vs_output(s.index) + c;
        }
        src(scratch, s, lane, true);
        return scratch;
    }

    void alu(const S::Inst& i, const S::OpInfo& info) {
        const bool mods = info.cls == S::OpClass::kF || info.cls == S::OpClass::kAny;
        const bool dot = i.op >= Op::kDp2 && i.op <= Op::kDp4;
        if (dot) {
            const uint8_t n = i.op == Op::kDp2 ? 2 : i.op == Op::kDp3 ? 3 : 4;
            for (uint8_t c = 0; c < n; ++c) {
                const auto a = float_operand(A, i.src[0], c);
                const auto b = float_operand(B, i.src[1], c);
                v2(Mul, c ? T : D, v(a), b);
                if (c) v2(Add, D, v(D), T);
            }
        }
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(i.dst.mask >> c & 1u)) continue;
            if (dot) copy(D + c, D);
            else if (i.op == Op::kMov && target == Isa::kGfx103 && ir.stage != S::Stage::kCompute) {
                src(D + c, i.src[0], c, mods);
            } else if (i.op == Op::kMul || i.op == Op::kAdd || i.op == Op::kMad) {
                const auto a = float_operand(A, i.src[0], c);
                const auto b = float_operand(B, i.src[1], c);
                if (i.op == Op::kMad) {
                    const auto addend = float_operand(C, i.src[2], c);
                    v2(Mul, D + c, v(a), b);
                    v2(Add, D + c, v(D + c), addend);
                } else v2(i.op == Op::kMul ? Mul : Add, D + c, v(a), b);
            } else {
                for (uint8_t s = 0; s < info.srcs; ++s) src(A + s, i.src[s], i.op == Op::kVoteAny ? 0 : c, mods);
                component(i.op, D + c);
            }
            if (mods && i.dst.sat && (i.op < Op::kSlt || i.op > Op::kSgt)) {
                cmp(FLt, kZero, D + c);
                v2(Select, D + c, kZero, D + c);
                v2(Min, D + c, 242, D + c);
            }
        }
    }

    // Gather all four lanes of every operand, then let the backend address the image.
    void texture(const S::Inst& i, const S::OpInfo& info) {
        if (io && io->direct_2d(target, i)) {
            // An implicit 2D sample only needs consecutive U,V in ALU scratch.
            src(A, i.src[0], 0, true);
            src(B, i.src[0], 1, true);
            if (!io->texture(*this, i, A, D)) ok = false;
            return;
        }
        const bool mods = i.op != Op::kTxs;
        for (uint8_t s = 0; s < info.srcs; ++s)
            for (uint8_t c = 0; c < 4; ++c) src(tex_ops() + 4 * s + c, i.src[s], c, mods);
        if (io) {
            if (!io->texture(*this, i, tex_ops(), D)) ok = false;
        } else {
            const uint32_t sbase = ir.stage == S::Stage::kCompute ? 8u : 10u;
            if (!emit_image_op(*this, i, tex_ops(), D, sbase, false, why)) ok = false;
        }
    }

    void interp(const S::Inst& i, const S::OpInfo& info) {
        for (uint8_t s = 0; s < info.srcs; ++s) {
            const bool mods = s == 0 || i.op == Op::kInterpO;
            for (uint8_t c = 0; c < 4; ++c) src(tex_ops() + 4 * s + c, i.src[s], c, mods);
        }
        if (!io->interp(*this, i, tex_ops(), D)) ok = false;
    }

    bool fail(const char* reason) {
        if (!why) why = reason;
        return false;
    }

    bool run() {
        prologue();
        for (const S::Inst& i : ir.code) {
            const auto& info = S::op_info(i.op);
            if (info.cls == S::OpClass::kCtl) control(i);
            else if (info.cls == S::OpClass::kMem) memory(i);
            else if (info.cls == S::OpClass::kTex) {
                texture(i, info);
            }
            else if (i.op == Op::kInterpC || i.op == Op::kInterpS || i.op == Op::kInterpO) {
                if (!io) return fail(info.name);
                interp(i, info);
            }
            else if (info.cls == S::OpClass::kD) return fail(info.name);
            else alu(i, info);
            if (!ok) return fail(info.name);
            if (i.dst.file == S::File::kTemp || i.dst.file == S::File::kOutput) commit(i.dst);
        }
        if (ir.stage == S::Stage::kCompute) end();
        return ok;
    }
};

} // namespace

bool compile_compute(Isa target, const S::Module& ir, ComputeShader& out) {
    out = {};
    if (target > Isa::kGfx11 || ir.stage != S::Stage::kCompute || !S::validate(ir)) return false;
    for (uint32_t size : ir.local_size)
        if (size > 1024) return false;
    // In WGP mode the workgroup spans four SIMD32s, 1024 wave32 VGPRs
    // each on GFX10. All its waves must fit simultaneously for barriers.
    const uint32_t threads = ir.local_size[0] * ir.local_size[1] * ir.local_size[2];
    bool tex = false;
    for (const auto& i : ir.code) tex |= S::op_info(i.op).cls == S::OpClass::kTex;
    const uint32_t regs = wave32_vgpr_alloc(target, FirstTemp + ir.temps * 4 + (tex ? FragmentIo::kTexRegs : 0u));
    if (regs > 256 || regs * ((threads + 127) / 128) > 1024) return false;
    Compiler cg(target, ir, out.code);
    if (!cg.run()) {
        out = {};
        return false;
    }
    out.num_vgprs = regs;
    out.lds_bytes = ir.shared_bytes;
    return true;
}

bool compile_fragment(Isa target, const S::Module& ir, FragmentIo& io, uint32_t live_sgpr, FragmentShader& out) {
    out = {};
    if (target > Isa::kGfx11 || ir.stage != S::Stage::kFragment || live_sgpr >= 11 || !S::validate(ir) ||
        !ir.images.empty()) return false;
    bool tex = false, has_interp = false, has_ms_in = false;
    for (const auto& in : ir.inputs)
        has_ms_in |= in.sem == S::Sem::kSampleId || in.sem == S::Sem::kSamplePos || in.sem == S::Sem::kSampleMask ||
                     in.sample || in.centroid;
    for (const auto& i : ir.code) {
        tex |= S::op_info(i.op).cls == S::OpClass::kTex && !io.direct_2d(target, i);
        has_interp |= i.op == Op::kInterpC || i.op == Op::kInterpS || i.op == Op::kInterpO;
        out.kills |= i.op == Op::kKill;
        out.derivatives |= i.op == Op::kDdx || i.op == Op::kDdy || i.op == Op::kTex || i.op == Op::kTxb ||
                           i.op == Op::kTxp || i.op == Op::kLodq || i.op == Op::kInterpS || i.op == Op::kInterpO;
    }
    const uint32_t fbase = (has_ms_in || has_interp) ? 20u : FirstTemp;
    const uint32_t ops_base = fbase + (ir.temps + ir.inputs.size() + ir.outputs.size()) * 4;
    const uint32_t bary = has_interp ? ops_base + FragmentIo::kTexRegs : 0;
    const uint32_t end = ops_base + (tex || has_interp ? FragmentIo::kTexRegs : 0) + (has_interp ? FragmentIo::kBaryRegs : 0);
    const uint32_t regs = wave32_vgpr_alloc(target, end);
    if (regs > 256) return (out.why = "pixel registers"), false;
    Compiler cg(target, ir, out.code);
    cg.first_temp = fbase;
    cg.io = &io;
    cg.live = live_sgpr;
    if (!cg.fragment(out.derivatives, bary)) {
        out = {};
        out.why = cg.why ? cg.why : "pixel interface";
        return false;
    }
    out.num_vgprs = regs;
    return true;
}

bool compile_vertex(Isa target, const gpu::pipe::State& st, const uint8_t* fs_inputs, uint32_t count,
                    VertexShader& out) {
    out = {};
    if (target > Isa::kGfx11 || !st.vs_ir || !st.fs_ir || count > 32 || st.nattrib > gpu::pipe::kMaxAttribs)
        return false;
    const auto& ir = *st.vs_ir;
    if (ir.stage != S::Stage::kVertex || st.fs_ir->stage != S::Stage::kFragment || !S::validate(ir) || ir.shared_bytes)
        return false;
    out.why = !ir.images.empty() ? "vertex storage access" : nullptr;
    if (out.why) return false;
    bool tex = false;
    for (const auto& i : ir.code) tex |= S::op_info(i.op).cls == S::OpClass::kTex;
    const uint32_t regs = wave32_vgpr_alloc(target, FirstTemp + (ir.temps + ir.inputs.size() + ir.outputs.size()) * 4 +
                                                    (tex ? FragmentIo::kTexRegs : 0u));
    if (regs > 256) return (out.why = "vertex registers"), false;
    uint32_t pos = S::kNoRel, clip_idx[2] = {S::kNoRel, S::kNoRel}, cull_idx[2] = {S::kNoRel, S::kNoRel};
    uint8_t params[32], clip_mask = 0, cull_mask = 0;
    for (uint32_t n = 0; n < count; ++n) params[n] = Compiler::kUnlinked;
    for (uint32_t i = 0; i < ir.outputs.size(); ++i) {
        const auto& o = ir.outputs[i];
        if (o.sem == S::Sem::kViewport || o.sem == S::Sem::kLayer)
            return (out.why = "viewport or layer output"), false;
        if (o.sem == S::Sem::kBackColor && (st.rs.flags & abi::kPipeRsTwoSide)) return (out.why = "two-sided colour"), false;
        if (o.sem == S::Sem::kPosition && !o.index) pos = i;
        if (o.sem == S::Sem::kClipDist && o.index < 2) clip_idx[o.index] = i, clip_mask |= static_cast<uint8_t>((o.mask & 0xfu) << (4 * o.index));
        if (o.sem == S::Sem::kCullDist && o.index < 2) cull_idx[o.index] = i, cull_mask |= static_cast<uint8_t>((o.mask & 0xfu) << (4 * o.index));
        for (uint32_t n = 0; n < count; ++n) {
            if (fs_inputs[n] >= st.fs_ir->inputs.size()) return false;
            const auto& in = st.fs_ir->inputs[fs_inputs[n]];
            if (o.sem == in.sem && o.index == in.index && o.sem != S::Sem::kPosition) params[n] = static_cast<uint8_t>(i);
        }
    }
    if (pos == S::kNoRel || ir.outputs.size() >= Compiler::kUnlinked) return (out.why = "no position"), false;
    uint32_t cc_out[2]{}, ncc = 0;
    // POS1.x carries the per-vertex size before any clip/cull vectors.
    if (target == Isa::kGfx103 && (st.rs.flags & abi::kPipeRsProgPointSize)) {
        for (uint32_t i = 0; i < ir.outputs.size(); ++i) {
            if (ir.outputs[i].sem != S::Sem::kPointSize) continue;
            if (clip_mask || cull_mask) return (out.why = "point size with clip/cull"), false;
            cc_out[ncc++] = FirstTemp + (ir.temps + ir.inputs.size() + i) * 4;
            out.point_size = true;
            break;
        }
    }
    for (uint32_t k = 0; k < 2; ++k) {
        if (clip_idx[k] != S::kNoRel && cull_idx[k] != S::kNoRel) return (out.why = "mixed clip/cull"), false;
        const uint32_t idx = clip_idx[k] != S::kNoRel ? clip_idx[k] : cull_idx[k];
        if (idx != S::kNoRel) cc_out[ncc++] = FirstTemp + (ir.temps + ir.inputs.size() + idx) * 4;
    }
    Compiler cg(target, ir, out.code);
    if (!cg.vertex(st, pos, params, count, cc_out[0], cc_out[1])) {
        out = {};
        out.why = cg.why ? cg.why : "vertex interface";
        return false;
    }
    out.num_vgprs = regs;
    out.instance_id = cg.instance_id;
    out.clip_mask = clip_mask;
    out.cull_mask = cull_mask;
    return true;
}

bool compile_vertex(Isa target, const gpu::pipe::State& st, uint32_t fs_input, VertexShader& out) {
    out = {};
    if (!st.fs_ir || fs_input >= st.fs_ir->inputs.size() || fs_input > 255) return false;
    const auto& in = st.fs_ir->inputs[fs_input];
    if (in.interp == S::Interp::kNoPerspective || !st.vs_ir) return false;
    bool linked = false;
    for (const auto& o : st.vs_ir->outputs) linked |= o.sem == in.sem && o.index == in.index && o.sem != S::Sem::kPosition;
    const uint8_t input = static_cast<uint8_t>(fs_input);
    return linked && compile_vertex(target, st, &input, 1, out);
}

namespace {
struct ImageDims {
    uint8_t coords, layer, dim;
    int8_t ref;
    bool cube, ms;
};
bool image_dims(S::TexTarget t, ImageDims& out) {
    switch (t) {
    case S::TexTarget::k1D: out = {1, 0, 0, -1, false, false}; return true;
    case S::TexTarget::k2D: case S::TexTarget::kRect: out = {2, 0, 1, -1, false, false}; return true;
    case S::TexTarget::k3D: out = {3, 0, 2, -1, false, false}; return true;
    case S::TexTarget::kCube: out = {3, 0, 3, -1, true, false}; return true;
    case S::TexTarget::k1DArray: out = {1, 1, 4, -1, false, false}; return true;
    case S::TexTarget::k2DArray: out = {2, 1, 5, -1, false, false}; return true;
    case S::TexTarget::kCubeArray: out = {3, 1, 3, -1, true, false}; return true;
    case S::TexTarget::k2DMS: out = {2, 0, 6, -1, false, true}; return true;
    case S::TexTarget::k2DMSArray: out = {2, 1, 7, -1, false, true}; return true;
    case S::TexTarget::kShadow1D: out = {1, 0, 0, 1, false, false}; return true;
    case S::TexTarget::kShadow2D: case S::TexTarget::kShadowRect: out = {2, 0, 1, 2, false, false}; return true;
    case S::TexTarget::kShadowCube: out = {3, 0, 3, 3, true, false}; return true;
    case S::TexTarget::kShadow1DArray: out = {1, 1, 4, 2, false, false}; return true;
    case S::TexTarget::kShadow2DArray: out = {2, 1, 5, 3, false, false}; return true;
    default: return false;
    }
}
} // namespace

bool emit_image_op(isa::Encoder& enc, const S::Inst& i, uint32_t ops, uint32_t dst,
                   uint32_t sbase, bool is_fs, const char*& why, bool direct_2d) {
    using S::Op;
    constexpr uint32_t kMipPtr = 72, kMipMeta = 74, kMipHdr = 76, kExecSave = 84, kWaveMask = 85,
                       kCurLod = 86, kOff = 87, kImage = 88, kSampler = 96, kScratch = 10, kImageStride = 64;
    ImageDims d;
    const bool offset = S::has_tex_offset(i);
    if (!image_dims(i.target, d) || (offset && (i.op == Op::kTxs || i.op == Op::kTxp))) return (why = "texture target"), false;
    uint32_t op10, op11;
    bool sampled = true;
    switch (i.op) {
    case Op::kTex: case Op::kTxp:
        if (is_fs) op10 = offset ? 48 : 32, op11 = offset ? 37 : 27;
        else op10 = offset ? 55 : 39, op11 = offset ? 41 : 31; // IMAGE_SAMPLE_LZ(_O)
        break;
    case Op::kTxd: op10 = offset ? 50 : 34, op11 = offset ? 38 : 28; break;
    case Op::kTxl: op10 = offset ? 52 : 36, op11 = offset ? 39 : 29; break;
    case Op::kTxb:
        if (!is_fs) return (why = "lod bias outside fragment"), false;
        op10 = offset ? 53 : 37, op11 = offset ? 40 : 30;
        break;
    case Op::kTxf: op10 = op11 = d.ms ? 0u : 1u, sampled = false; break; // IMAGE_LOAD (MS) or IMAGE_LOAD_MIP
    case Op::kTxs: op10 = 14, op11 = 23, sampled = false; break; // IMAGE_GET_RESINFO
    default: return false;
    }
    if (d.ms && sampled) return (why = "msaa texture op"), false;
    if (d.cube && (i.op == Op::kTxf || i.op == Op::kTxd || i.op == Op::kTxp || (d.layer && i.op == Op::kTxs)))
        return (why = "cube texture op"), false;
    if (d.ref >= 0) {
        if (!sampled || (i.op == Op::kTxp && d.ref >= 3)) return (why = "shadow texture op"), false;
        op10 += 8, op11 += 5; // IMAGE_SAMPLE_C*
    }
    const uint32_t base = direct_2d ? ops : ops + 12;
    auto emit_img = [&](uint32_t o10, uint32_t o11, bool smp, uint32_t out_r) {
        const uint32_t samp = smp ? kSampler / 4 : 0;
        if (enc.gfx11()) {
            enc.word(0xf0000f00u | o11 << 18 | uint32_t{d.dim} << 2 | (smp ? 0 : 1u << 7));
            enc.word(base | out_r << 8 | (kImage / 4) << 16 | samp << 26);
        } else {
            enc.word(0xf0000f00u | o10 << 18 | uint32_t{d.dim} << 3 | (smp ? 0 : 1u << 12));
            enc.word(base | out_r << 8 | (kImage / 4) << 16 | samp << 21);
        }
        enc.wait_vm();
    };
    auto build_addr = [&](bool mip_mode, uint32_t& coord_start) -> uint32_t {
        uint32_t n = 0;
        auto at = [&] { return base + n++; };
        coord_start = 0;
        if (i.op == Op::kTxs) {
            if (d.ms || mip_mode) enc.imm(at(), 0);
            else enc.copy(at(), ops);
            return n;
        }
        if (i.op == Op::kTxp) enc.v1(isa::Rcp, kScratch, isa::v(ops + 3));
        if (offset && sampled)
            enc.imm(at(), (uint32_t(i.offset[0]) & 63) | (uint32_t(i.offset[1]) & 63) << 8 | (uint32_t(i.offset[2]) & 63) << 16);
        if (!mip_mode && i.op == Op::kTxb) enc.copy(at(), ops + 4);
        if (d.ref >= 0) {
            const uint32_t r = at();
            if (i.op == Op::kTxp) enc.v2(isa::Mul, r, isa::v(ops + d.ref), kScratch);
            else enc.copy(r, ops + d.ref);
        }
        if (!mip_mode && i.op == Op::kTxd) {
            for (uint32_t k = 0; k < d.coords; ++k) enc.copy(at(), ops + 4 + k);
            for (uint32_t k = 0; k < d.coords; ++k) enc.copy(at(), ops + 8 + k);
        }
        coord_start = n;
        if (d.cube) {
            const uint32_t u = at(), vr = at(), id = at();
            enc.cube(3, kScratch, ops, ops + 1, ops + 2); // ma = 2 * max(|x|,|y|,|z|)
            enc.v1(isa::Rcp, kScratch, isa::v(kScratch));
            enc.cube(1, u, ops, ops + 1, ops + 2); // sc
            enc.cube(2, vr, ops, ops + 1, ops + 2); // tc
            enc.cube(0, id, ops, ops + 1, ops + 2); // face id
            enc.v2(isa::Mul, u, isa::v(u), kScratch);
            enc.v2_imm(isa::Add, u, 0x3fc00000u, u); // + 1.5
            enc.v2(isa::Mul, vr, isa::v(vr), kScratch);
            enc.v2_imm(isa::Add, vr, 0x3fc00000u, vr); // + 1.5
            if (d.layer) {
                enc.v2_imm(isa::Add, kScratch, 0x3f000000u, ops + 3);
                enc.v1(isa::Floor, kScratch, isa::v(kScratch));
                enc.v2_imm(isa::Mul, kScratch, 0x41000000u, kScratch); // * 8.0
                enc.v2(isa::Add, id, isa::v(kScratch), id);
            }
        } else {
            for (uint32_t k = 0; k < d.coords; ++k) {
                const uint32_t r = at();
                if (i.op == Op::kTxp) enc.v2(isa::Mul, r, isa::v(ops + k), kScratch);
                else if (i.op == Op::kTxf && i.offset[k]) enc.v2_imm(isa::IAdd, r, uint32_t(int32_t(i.offset[k])), ops + k);
                else enc.copy(r, ops + k);
            }
            if (d.layer) {
                const uint32_t r = at();
                if (sampled) {
                    // Nearest layer as in gpu::sw. Clamping is part of the descriptor.
                    enc.v2_imm(isa::Add, r, 0x3f000000u, ops + d.coords);
                    enc.v1(isa::Floor, r, isa::v(r));
                } else enc.copy(r, ops + d.coords);
            }
        }
        if (!mip_mode && (i.op == Op::kTxl || i.op == Op::kTxf)) enc.copy(at(), ops + 4);
        return n;
    };
    const uint32_t table = i.unit * kImageStride;
    enc.word(0xf40c0000u | (kImage << 6) | (sbase >> 1)); // S_LOAD_DWORDX8 s[88:95], s[sbase:sbase+1]
    enc.word((enc.gfx11() ? 0xf8000000u : 0xfa000000u) | table);
    if (sampled) {
        enc.word(0xf4080000u | (kSampler << 6) | (sbase >> 1)); // S_LOAD_DWORDX4 s[96:99], s[sbase:sbase+1]
        enc.word((enc.gfx11() ? 0xf8000000u : 0xfa000000u) | (table + 32));
    }
    if (direct_2d) {
        // Keep implicit derivatives and min/mag filtering, but skip the mip table.
        enc.wait_lgkm();
        emit_img(op10, op11, true, dst);
        return enc.ok;
    }
    if (d.ms) {
        enc.wait_lgkm();
        uint32_t cs = 0;
        build_addr(false, cs);
        emit_img(op10, op11, sampled, dst);
        return enc.ok;
    }
    // Load mip metadata (ptr[0..1], info, 0) from the unit's upper 16 bytes.
    enc.word(0xf4080000u | (kMipPtr << 6) | (sbase >> 1)); // S_LOAD_DWORDX4 s[72:75], s[sbase:sbase+1]
    enc.word((enc.gfx11() ? 0xf8000000u : 0xfa000000u) | (table + 48));
    enc.wait_lgkm();
    auto s_and_imm = [&](uint32_t sd, uint32_t sa, uint32_t imm) {
        const uint32_t op = enc.gfx11() ? 0x8b000000u : 0x87000000u;
        const uint32_t sel = isa::Encoder::selector(imm);
        enc.word(op | (sd << 16) | (sel << 8) | sa);
        if (sel == isa::kLit) enc.word(imm);
    };
    auto s_lshl_imm = [&](uint32_t sd, uint32_t sa, uint32_t sh) {
        enc.word((enc.gfx11() ? 0x84000000u : 0x8e000000u) | (sd << 16) | ((isa::kZero + sh) << 8) | sa);
    };
    auto s_xor = [&](uint32_t sd, uint32_t sa, uint32_t sb) {
        enc.word((enc.gfx11() ? 0x8d000000u : 0x89000000u) | (sd << 16) | (sb << 8) | sa);
    };
    auto br_placeholder = [&](uint32_t op10_br, uint32_t op11_br) -> size_t {
        enc.before_branch();
        const size_t at = enc.code.size();
        enc.word(enc.gfx11() ? op11_br : op10_br);
        return at;
    };
    auto patch_br = [&](size_t at) {
        const size_t fwd = enc.code.size() - at - 1;
        if (fwd > 32767u) enc.ok = false;
        else if (at < enc.code.size()) enc.code[at] |= static_cast<uint16_t>(fwd);
    };
    // Sampled ops take the mip path when mip_filter != None (bits 5:4); kTxf/kTxs when has_mip (bit 6).
    s_and_imm(kOff, kMipMeta, sampled ? 0x30u : 0x40u);
    const size_t br_mip = br_placeholder(0xbf850000u, 0xbfa20000u); // S_CBRANCH_SCC1 mip_path
    // Fast single-level path
    uint32_t cs = 0;
    build_addr(false, cs);
    emit_img(op10, op11, sampled, dst);
    const size_t br_done_single = br_placeholder(0xbf820000u, 0xbfa00000u); // S_BRANCH done
    // Mipmapped path: load 32-byte header (min_lod, max_lod, lod_bias, flags, w0, h0, d0, 0).
    patch_br(br_mip);
    enc.word(0xf40c0000u | (kMipHdr << 6) | (kMipPtr >> 1)); // S_LOAD_DWORDX8 s[76:83], s[72:73], 0
    enc.word(enc.gfx11() ? 0xf8000000u : 0xfa000000u);
    enc.wait_lgkm();
    s_and_imm(kMipHdr + 7, kMipHdr + 3, 15u); // s83 = max_idx
    auto waterfall = [&](uint32_t v_lod, uint32_t o10, uint32_t o11, bool smp, uint32_t out_r) {
        enc.smov(kExecSave, isa::kExec);
        const size_t loop = enc.code.size();
        enc.word(0x7e000000u | (kCurLod << 17) | (2u << 9) | isa::v(v_lod)); // V_READFIRSTLANE_B32 s86, v_lod
        enc.cmp(isa::IEq, kCurLod, v_lod);
        enc.mask(kWaveMask);
        s_lshl_imm(kOff, kCurLod, 5u); // * 32
        enc.word(0xf40c0000u | (kImage << 6) | (kMipPtr >> 1)); // S_LOAD_DWORDX8 s[88:95], s[72:73], s87 offset:32
        enc.word((kOff << 25) | 32u);
        enc.wait_lgkm();
        emit_img(o10, o11, smp, out_r);
        s_xor(isa::kExec, isa::kExec, kWaveMask);
        enc.repeat(loop);
        enc.smov(isa::kExec, kExecSave);
    };
    const uint32_t v_lod_f = ops + 19, v_lod0 = ops + 20, v_lod1 = ops + 21, v_frac = ops + 22,
                   v_c1 = ops + 23, v_tmp = ops + 27;
    if (!sampled) {
        // kTxf / kTxs: explicit integer LOD; out-of-range LOD returns zero.
        enc.copy(v_lod0, i.op == Op::kTxs ? ops : ops + 4);
        for (uint32_t c = 0; c < 4; ++c) enc.imm(dst + c, 0);
        enc.cmp(isa::UGe, kMipHdr + 7, v_lod0); // max_idx >= v_lod0
        enc.smov(kWaveMask, isa::kExec);
        enc.narrow();
        const size_t br_oob = br_placeholder(0xbf880000u, 0xbfa50000u); // S_CBRANCH_EXECZ
        uint32_t mcs = 0;
        build_addr(true, mcs);
        const uint32_t lo10 = i.op == Op::kTxs ? 14u : 0u, lo11 = i.op == Op::kTxs ? 23u : 0u;
        waterfall(v_lod0, lo10, lo11, false, dst);
        patch_br(br_oob);
        enc.smov(isa::kExec, kWaveMask);
        patch_br(br_done_single);
        return enc.ok;
    }
    // Sampled mipmapped op: build coords at base, compute LOD, then sample level(s) via IMAGE_SAMPLE_L(_C)(_O).
    uint32_t mcs = 0;
    const uint32_t lod_slot = base + build_addr(true, mcs);
    const uint32_t d_coords = d.cube ? 2u : d.coords;
    if (i.op == Op::kTxl) {
        enc.copy(v_lod_f, ops + 4);
    } else if (!is_fs && i.op != Op::kTxd) {
        enc.v1(isa::Mov, v_lod_f, kMipHdr + 2); // lod_bias
    } else {
        enc.imm(v_c1, 0); // dx2
        enc.imm(v_c1 + 1, 0); // dy2
        for (uint32_t k = 0; k < d_coords; ++k) {
            const uint32_t sz = kMipHdr + 4 + k;
            if (i.op == Op::kTxd) {
                enc.v2(isa::Mul, v_tmp, sz, ops + 4 + k);
                enc.fma(v_c1, v_tmp, v_tmp, isa::v(v_c1));
                enc.v2(isa::Mul, v_tmp, sz, ops + 8 + k);
                enc.fma(v_c1 + 1, v_tmp, v_tmp, isa::v(v_c1 + 1));
            } else {
                enc.quad_diff(v_tmp, base + mcs + k, v_c1 + 2, false);
                enc.v2(isa::Mul, v_tmp, sz, v_tmp);
                enc.fma(v_c1, v_tmp, v_tmp, isa::v(v_c1));
                enc.quad_diff(v_tmp, base + mcs + k, v_c1 + 2, true);
                enc.v2(isa::Mul, v_tmp, sz, v_tmp);
                enc.fma(v_c1 + 1, v_tmp, v_tmp, isa::v(v_c1 + 1));
            }
        }
        enc.v2(isa::Max, v_lod_f, isa::v(v_c1), v_c1 + 1);
        enc.v1(isa::Log, v_lod_f, isa::v(v_lod_f));
        enc.v2_imm(isa::Mul, v_lod_f, 0x3f000000u, v_lod_f); // * 0.5
        enc.v2(isa::Add, v_lod_f, kMipHdr + 2, v_lod_f); // + sampler lod_bias
        if (i.op == Op::kTxb) enc.v2(isa::Add, v_lod_f, isa::v(ops + 4), v_lod_f);
    }
    // Clamp to [min_lod, max_lod] and feed IMAGE_SAMPLE_L so mag/min filter selection matches lod <= 0.
    enc.v2(isa::Max, v_lod_f, kMipHdr + 0, v_lod_f);
    enc.v2(isa::Min, v_lod_f, kMipHdr + 1, v_lod_f);
    enc.copy(lod_slot, v_lod_f);
    // Clamp to [0, max_idx] for mip table indexing.
    enc.v1(isa::U2F, v_tmp, kMipHdr + 7);
    enc.v2(isa::Max, v_frac, isa::kZero, v_lod_f);
    enc.v2(isa::Min, v_frac, isa::v(v_tmp), v_frac);
    uint32_t lop10 = offset ? 52u : 36u, lop11 = offset ? 39u : 29u; // IMAGE_SAMPLE_L(_O)
    if (d.ref >= 0) lop10 += 8u, lop11 += 5u; // IMAGE_SAMPLE_C_L(_O)
    // Bit 5 of flags (s79) = trilinear (PipeMipFilter::kLinear == 2).
    enc.word(0xbf0d0000u | ((isa::kZero + 5u) << 8) | (kMipHdr + 3)); // S_BITCMP1_B32 s79, 5
    const size_t br_trilin = br_placeholder(0xbf850000u, 0xbfa20000u); // S_CBRANCH_SCC1 trilinear
    // Nearest mip level: round(v_frac)
    enc.v2_imm(isa::Add, v_frac, 0x3f000000u, v_frac);
    enc.v1(isa::Floor, v_frac, isa::v(v_frac));
    enc.v1(isa::F2U, v_lod0, isa::v(v_frac));
    enc.v2(isa::UMin, v_lod0, kMipHdr + 7, v_lod0);
    waterfall(v_lod0, lop10, lop11, true, dst);
    const size_t br_done_near = br_placeholder(0xbf820000u, 0xbfa00000u); // S_BRANCH done
    // Trilinear: sample floor(v_frac) and min(floor+1, max_idx), lerp by frac.
    patch_br(br_trilin);
    enc.v1(isa::Floor, v_tmp, isa::v(v_frac));
    enc.v1(isa::F2U, v_lod0, isa::v(v_tmp));
    enc.v2(isa::Sub, v_frac, isa::v(v_frac), v_tmp);
    enc.v2(isa::IAdd, v_lod1, isa::kOne, v_lod0);
    enc.v2(isa::UMin, v_lod1, kMipHdr + 7, v_lod1);
    waterfall(v_lod0, lop10, lop11, true, dst);
    waterfall(v_lod1, lop10, lop11, true, v_c1);
    for (uint32_t c = 0; c < 4; ++c) {
        enc.v2(isa::Sub, v_tmp, isa::v(v_c1 + c), dst + c);
        enc.fma(dst + c, v_tmp, v_frac, isa::v(dst + c));
    }
    patch_br(br_done_single);
    patch_br(br_done_near);
    return enc.ok;
}

} // namespace fb::rdna
