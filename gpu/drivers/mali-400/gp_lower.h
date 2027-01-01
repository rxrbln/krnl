// Lower the shared shader IR to a scalar dataflow graph for the Utgard GP
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "core/shader/ir.h"
#include "core/util/sw_fmt.h"
#include "drivers/mali-400/gp_codegen.h"
#include "drivers/mali-400/gp_input.h"

namespace fb::gp {

namespace ir = gpu::shader;
namespace fm = gpu::fmath;

// Bounds are propagated through the position expression. Decline a batch
// that could need homogeneous clipping before the first hardware command.
struct Interval {
    float lo = -1e30f, hi = 1e30f;
    Interval operator+(Interval b) const { return {lo + b.lo, hi + b.hi}; }
    Interval operator*(Interval b) const {
        return {fm::min(fm::min(lo * b.lo, lo * b.hi), fm::min(hi * b.lo, hi * b.hi)),
                fm::max(fm::max(lo * b.lo, lo * b.hi), fm::max(hi * b.lo, hi * b.hi))};
    }
};

// Bounds of the untransformed attributes can stay with a resident draw.
// Provoking copies only contribute to color and never affect position.
struct AttributeBounds {
    Interval channels[4 * gpu::pipe::kMaxAttribs];
    unsigned attribs = 0;

    bool measure(const mali::Inputs& in, bool flat) {
        attribs = in.attribs;
        if (!attribs || attribs > gpu::pipe::kMaxAttribs || in.data.empty() ||
            in.data.size() % (4 * attribs)) return false;
        const unsigned lanes = attribs * (flat ? 2 : 4);
        for (unsigned i = 0; i < lanes; ++i) channels[i] = {in.data[i], in.data[i]};
        for (unsigned j = 0; j < in.data.size(); j += attribs * 4) {
            for (unsigned i = 0; i < lanes; ++i) {
                const float v = in.data[j + i];
                if (!fm::isfinite(v)) return false;
                if (v < channels[i].lo) channels[i].lo = v;
                if (v > channels[i].hi) channels[i].hi = v;
            }
        }
        return true;
    }
};

struct Compiler {
    using Id = uint16_t;
    struct Node {
        Op op;
        Id args[3];
        Ref ref;
        Interval range;
        unsigned uses;
        bool predicate;
        bool folded = false, position = false;
    };
    static constexpr unsigned kNodes = 1536, kTemps = 64, kMaxVaryings = 4;
    Node nodes[kNodes];
    Id temps[kTemps][4], outputs[ir::kMaxIo][4], attrs[16][4];
    Id saved[kTemps + ir::kMaxIo][4];
    Interval bounds[2];
    unsigned count, nwords;
    uint32_t words[1024];
    bool failed;
    Program program;

    // Keep a bounded copy of the IR, never a pointer into the client's
    // shader object. Only uniforms involved in folding specialize a program.
    struct Binding {
        Id id, buf;
        uint64_t off;
    } bindings[1024];
    unsigned nbindings, lanes;
    bool cached = false, half;
    uint64_t revision = 0;
    unsigned provoking = 0;
    gpu::pipe::Viewport viewport;
    unsigned origin_x, origin_y;
    gpu::Vec<ir::Inst> code;
    gpu::Vec<uint32_t> imm;
    Id *position = nullptr, *varyings[kMaxVaryings]{};
    unsigned nvaryings = 0;
    Id window[4], window_scale[3], window_center[3], proof[kNodes];
    unsigned nproof = 0, attribs = 0;
    Id transform[4][4], model[4][4];
    unsigned transform_input = 0, used_inputs = 0;
    bool implicit_w = false, two_stage = false;
    bool matrix = false;

    bool read(const gpu::pipe::State& st, const Binding& b, uint32_t& word) const {
        if (b.buf >= gpu::pipe::kMaxCbufs) return false;
        const auto& cb = st.cb[0][b.buf];
        const auto* base = cb.cpu ? cb.cpu : gpu::sw::mem_at(static_cast<const uint8_t*>(nullptr), cb.mem.vram);
        const uint64_t size = cb.cpu || (cb.bytes && cb.bytes < cb.mem.size) ? cb.bytes : cb.mem.size;
        if (!base || b.off + 4 > size) return false;
        word = abi::rd_le32(base + b.off);
        return fm::isfinite(fm::from_bits(word));
    }

    bool set_uniform(Id id, uint32_t word) {
        auto& n = nodes[id];
        auto& prev = words[n.ref.index * 4 + n.ref.lane];
        if ((n.folded && prev != word) || !fm::isfinite(fm::from_bits(word))) return false;
        prev = word;
        n.range.lo = n.range.hi = fm::from_bits(word);
        return true;
    }

    bool update(const gpu::pipe::State& st) {
        for (unsigned i = 0; i < nbindings; ++i) {
            const auto& b = bindings[i];
            uint32_t word;
            if (!read(st, b, word) || !set_uniform(b.id, word)) return false;
        }
        return true;
    }

    Id node(Node n) {
        if (count == kNodes) return failed = true, 0;
        nodes[count] = n;
        return count++;
    }

    Id literal(float v, bool pred = false) {
        if (!fm::isfinite(v) || nwords == 1024) return failed = true, 0;
        const unsigned i = nwords++;
        words[i] = fm::bits(v);
        return node({Op::kMov, {}, uniform(i / 4, i % 4), {v, v}, 0, pred});
    }

    bool constant(Id id) const { return nodes[id].ref.file == File::kUniform; }
    float value(Id id) { nodes[id].folded = true; return nodes[id].range.lo; }

    Id calc(Op op, Id a, Id b = 0, Id c = 0) {
        if (op != Op::kSelect && (nodes[a].predicate || nodes[b].predicate)) return failed = true, 0;
        if (op == Op::kSelect) {
            if (!nodes[a].predicate) return failed = true, 0;
            if (constant(a)) return value(a) ? b : c;
            if (b == c) return b;
            // An IR temporary can change type in a branch. Reject a
            // mismatched join only if its value is subsequently read.
            if (nodes[b].predicate != nodes[c].predicate) return UINT16_MAX;
        }
        const bool pred = op == Op::kLt || op == Op::kGe || (op == Op::kSelect && nodes[b].predicate);
        if (constant(a) && constant(b) && constant(c)) {
            const float f = value(a), g = value(b);
            switch (op) {
            case Op::kNeg: return literal(-f);
            case Op::kAdd: return literal(f + g);
            case Op::kMul: return literal(f * g);
            case Op::kMax: return literal(fm::max(f, g));
            case Op::kMin: return literal(fm::min(f, g));
            case Op::kLt: return literal(f < g, true);
            case Op::kGe: return literal(f >= g, true);
            case Op::kRsq: if (f > 0) return literal(fm::rsqrt(f)); break;
            case Op::kRcp: if (f != 0) return literal(1.0f / f); break;
            default: break;
            }
        }
        return node({op, {a, b, c}, {}, {}, 0, pred});
    }

    // Evaluate only the live position subgraph after binding the draw's
    // current attributes and uniforms. This also runs on cache hits.
    Interval range(const Node& n) const {
        const auto x = nodes[n.args[0]].range, y = nodes[n.args[1]].range;
        const auto c = n.args[2];
        Interval r;
        switch (n.op) {
        case Op::kNeg: r = {-x.hi, -x.lo}; break;
        case Op::kAdd: r = x + y; break;
        case Op::kMul: r = x * y; break;
        case Op::kRcp: if (x.lo > 0) r = {1 / x.hi, 1 / x.lo}; break;
        case Op::kMin: r = {fm::min(x.lo, y.lo), fm::min(x.hi, y.hi)}; break;
        case Op::kMax: r = {fm::max(x.lo, y.lo), fm::max(x.hi, y.hi)}; break;
        case Op::kSelect: r = {fm::min(y.lo, nodes[c].range.lo), fm::max(y.hi, nodes[c].range.hi)}; break;
        default: break;
        }
        return r;
    }

    Id source(const gpu::pipe::State& st, const ir::Src& s, unsigned channel) {
        if (s.rel != ir::kNoRel) return failed = true, 0;
        unsigned k = ir::swz_comp(s.swizzle, channel);
        Id id;
        switch (s.file) {
        case ir::File::kTemp: id = temps[s.index][k]; break;
        case ir::File::kInput: id = attrs[s.index][k]; break;
        case ir::File::kImm: id = literal(fm::from_bits(st.vs_ir->imm[s.index * 4 + k])); break;
        case ir::File::kConst: {
            if (nbindings == 1024) return failed = true, 0;
            auto& binding = bindings[nbindings++];
            binding = {0, s.buf, uint64_t{s.index} * 16 + k * 4};
            uint32_t word;
            if (!read(st, binding, word)) return failed = true, 0;
            binding.id = id = literal(fm::from_bits(word));
            break;
        }
        default: return failed = true, 0;
        }
        if (id == UINT16_MAX) return failed = true, 0;
        if (s.abs) id = calc(Op::kMax, id, calc(Op::kNeg, id));
        if (s.neg) id = calc(Op::kNeg, id);
        return id;
    }

    Id lower(ir::Op op, Id a, Id b, Id c) {
        using O = ir::Op;
        switch (op) {
        case O::kMov: return a;
        case O::kMul: return calc(Op::kMul, a, b);
        case O::kAdd: return calc(Op::kAdd, a, b);
        case O::kMad: return calc(Op::kAdd, calc(Op::kMul, a, b), c);
        case O::kRcp: return calc(Op::kRcp, a);
        case O::kRsq: return calc(Op::kRsq, a);
        case O::kMin: return calc(Op::kMin, a, b);
        case O::kMax: return calc(Op::kMax, a, b);
        case O::kDiv: return calc(Op::kMul, a, calc(Op::kRcp, b));
        case O::kSqrt: return calc(Op::kSelect, calc(Op::kLt, 0, a), calc(Op::kMul, a, calc(Op::kRsq, a)), 0);
        case O::kPow:
            // x^0 and 0^y need explicit handling at zero. A negative
            // exponent outside the real domain needs the shared evaluator.
            if (constant(b) && value(b) == 0) return literal(1);
            if (constant(b) && value(b) > 0)
                return calc(Op::kSelect, calc(Op::kLt, 0, a),
                            calc(Op::kExp2, calc(Op::kMul, calc(Op::kLog2, a), b)), 0);
            break;
        case O::kSlt: return calc(Op::kLt, a, b);
        case O::kSgt: return calc(Op::kLt, b, a);
        case O::kSge: return calc(Op::kGe, a, b);
        case O::kSle: return calc(Op::kGe, b, a);
        case O::kSeq:
            if (constant(a) && constant(b) && !nodes[a].predicate && !nodes[b].predicate)
                return literal(value(a) == value(b), true);
            break;
        case O::kNot:
            if (nodes[a].predicate) return calc(Op::kSelect, a, literal(0, true), literal(1, true));
            break;
        case O::kSel: return calc(Op::kSelect, a, b, c);
        default: break;
        }
        return failed = true, 0;
    }

    // Only pure, single-level conditional blocks can be predicated here.
    bool translate(const gpu::pipe::State& st) {
        using O = ir::Op;
        Id guard = 0;
        for (const auto& i : st.vs_ir->code) {
            if (i.op == O::kNop) continue;
            if (i.op == O::kIf) {
                if (guard) return false;
                guard = source(st, i.src[0], 0);
                if (!nodes[guard].predicate) return false;
                __builtin_memcpy(saved, temps, sizeof(temps));
                __builtin_memcpy(saved + kTemps, outputs, sizeof(outputs));
                continue;
            }
            if (i.op == O::kEndIf) {
                if (!guard) return false;
                if (!constant(guard)) {
                    for (unsigned j = 0; j < kTemps + ir::kMaxIo; ++j) {
                        Id* dst = j < kTemps ? temps[j] : outputs[j - kTemps];
                        for (unsigned k = 0; k < 4; ++k) {
                            const Id old = saved[j][k];
                            if (old != dst[k]) dst[k] = old == UINT16_MAX ? old : calc(Op::kSelect, guard, dst[k], old);
                        }
                    }
                }
                guard = 0;
                continue;
            }
            if (i.exact || ir::op_info(i.op).srcs > 3 || i.dst.rel != ir::kNoRel ||
                (i.dst.file != ir::File::kTemp && i.dst.file != ir::File::kOutput)) return false;
            if (guard && constant(guard) && !value(guard)) continue;
            Id* dst = i.dst.file == ir::File::kTemp ? temps[i.dst.index] : outputs[i.dst.index];
            Id result[4]{};
            Id dot = 0;
            const unsigned n = i.op == O::kDp2 ? 2 : i.op == O::kDp3 ? 3 : i.op == O::kDp4 ? 4 : 0;
            for (unsigned k = 0; k < n; ++k) {
                const Id v = calc(Op::kMul, source(st, i.src[0], k), source(st, i.src[1], k));
                dot = k ? calc(Op::kAdd, dot, v) : v;
            }
            for (unsigned k = 0; k < 4; ++k) {
                if (!(i.dst.mask & (1u << k))) continue;
                Id v = dot;
                if (!n) {
                    Id args[3]{};
                    for (unsigned a = 0; a < ir::op_info(i.op).srcs; ++a) args[a] = source(st, i.src[a], k);
                    v = lower(i.op, args[0], args[1], args[2]);
                }
                if (v == UINT16_MAX) return false;
                if (i.dst.sat) v = calc(Op::kMin, calc(Op::kMax, v, 0), literal(1));
                result[k] = v;
            }
            if (failed) return false;
            for (unsigned k = 0; k < 4; ++k) if (i.dst.mask & (1u << k)) dst[k] = result[k];
        }
        return !guard;
    }

    // Visit only live nodes. Allocate scalar register lanes until their last use.
    bool export4(const Id* ids, unsigned slot, unsigned attr_offset) {
        uint64_t free = ~uint64_t{0};
        for (unsigned i = 0; i < count; ++i) nodes[i].uses = 0;
        for (unsigned k = 0; k < 4; ++k) ++nodes[ids[k]].uses;
        for (unsigned i = count; i--;) {
            const auto& n = nodes[i];
            if (!slot && n.uses) nodes[i].position = true;
            if (n.uses && n.ref.file == File::kAttr) used_inputs |= 1u << n.ref.index;
            if (n.uses && n.ref.file == File::kNone)
                for (Id a : n.args) ++nodes[a].uses;
        }
        for (unsigned i = 0; i < count; ++i) {
            auto& n = nodes[i];
            if (!n.uses || n.ref.file != File::kNone) continue;
            Ref args[3];
            for (unsigned k = 0; k < 3; ++k) {
                auto& src = nodes[n.args[k]];
                args[k] = src.ref;
                if (args[k].file == File::kAttr) args[k].index += attr_offset;
                if (!--src.uses && src.ref.file == File::kReg)
                    free |= uint64_t{1} << (4 * src.ref.index + src.ref.lane);
            }
            if (!free) return false;
            const unsigned idx = __builtin_ctzll(free);
            free &= free - 1;
            n.ref = reg(idx / 4, idx % 4);
            if (!program.emit(n.op, n.ref, args[0], args[1], args[2])) return false;
        }
        for (unsigned k = 0; k < 4; ++k) {
            auto src = nodes[ids[k]].ref;
            if (src.file == File::kAttr) src.index += attr_offset;
            if (!program.emit(Op::kMov, varying(slot, k), src)) return false;
        }
        for (unsigned i = 0; i < count; ++i) if (nodes[i].ref.file == File::kReg) nodes[i].ref = {};
        return true;
    }

    template<typename T>
    static bool same(const gpu::Vec<T>& a, const gpu::Vec<T>& b) {
        return a.size() == b.size() && (a.empty() || !__builtin_memcmp(a.data(), b.data(), a.size() * sizeof(T)));
    }

    // The viewport transform uses ordinary GP uniforms. Rebind them
    // across subviews unless constant folding baked a value into the code.
    bool window_uniforms(const gpu::pipe::State& st, const gpu::pipe::Rect& area, bool create) {
        if (!create && origin_x == area.x && origin_y == area.y &&
            !__builtin_memcmp(&viewport, &st.vp, sizeof(viewport))) return true;
        const auto& vp = st.vp;
        const float scale[] = {vp.w / 2, vp.h / 2, (vp.zfar - vp.znear) * (half ? 1.0f : 0.5f)};
        const float center[] = {vp.x + scale[0] - area.x, vp.y + scale[1] - area.y, vp.znear + (half ? 0 : scale[2])};
        for (unsigned i = 0; i < 3; ++i) {
            if (create) {
                window_scale[i] = literal(scale[i]);
                window_center[i] = literal(center[i]);
            } else if (!set_uniform(window_scale[i], fm::bits(scale[i])) ||
                       !set_uniform(window_center[i], fm::bits(center[i]))) return false;
        }
        viewport = vp;
        origin_x = area.x;
        origin_y = area.y;
        return !failed;
    }

    // Resolve the shader and uniform specialization before fetching any vertices.
    bool specialize(const gpu::pipe::State& st, const ir::Io* inputs, unsigned ninputs, bool flat,
                    const gpu::pipe::Rect& area, unsigned flat_mask = ~0u) {
        const auto& vs = *st.vs_ir;
        if (ninputs > kMaxVaryings || vs.temps > kTemps || vs.code.size() > 256 ||
            vs.inputs.empty() || vs.inputs.size() > (flat ? 8u : 16u) ||
            vs.outputs.size() > ir::kMaxIo || !vs.arrays.empty() ||
            !vs.samplers.empty() || !vs.images.empty() || !vs.sbufs.empty()) return false;
        Id* pos = nullptr;
        Id* vars[kMaxVaryings]{};
        for (unsigned i = 0; i < vs.outputs.size(); ++i) {
            const auto& out = vs.outputs[i];
            if (out.sem == ir::Sem::kPosition && out.mask == 15) {
                pos = outputs[i];
                continue;
            }
            bool matched = false;
            for (unsigned v = 0; v < ninputs; ++v) {
                if (out.sem == inputs[v].sem && out.index == inputs[v].index) {
                    vars[v] = outputs[i];
                    matched = true;
                    break;
                }
            }
            if (!matched && out.sem != ir::Sem::kColor && out.sem != ir::Sem::kGeneric && out.sem != ir::Sem::kTexCoord)
                return false;
        }
        if (!pos) return false;
        for (unsigned v = 0; v < ninputs; ++v) if (!vars[v]) return false;

        const bool half_z = st.rs.flags & abi::kPipeRsClipHalfZ;
        const unsigned n = vs.inputs.size() * 4;
        flat_mask = flat ? flat_mask & ((1u << ninputs) - 1u) : 0u;
        bool same_vars = (nvaryings == ninputs);
        for (unsigned v = 0; same_vars && v < ninputs; ++v) same_vars = (varyings[v] == vars[v]);
        if (!(cached && position == pos && same_vars && lanes == n && provoking == flat_mask &&
              half == half_z && same(code, vs.code) && same(imm, vs.imm) && update(st) &&
              window_uniforms(st, area, false))) {
            cached = false;
            position = pos;
            nvaryings = ninputs;
            for (unsigned v = 0; v < ninputs; ++v) varyings[v] = vars[v];
            for (unsigned v = ninputs; v < kMaxVaryings; ++v) varyings[v] = nullptr;
            half = half_z;
            lanes = n;
            provoking = flat_mask;
            if (!build(st, area)) return false;
            ++revision;
            nproof = 0;
            for (unsigned i = 0; i < count; ++i)
                if (nodes[i].position && nodes[i].ref.file == File::kNone) proof[nproof++] = i;
            matrix = matrix_position();
            cached = code.copy_from(vs.code) && imm.copy_from(vs.imm);
        }
        attribs = vs.inputs.size() * (flat ? 2u : 1u);
        return true;
    }

    // Match the shared shader lowerer's matrix * vector expression. Cache
    // node IDs, not coefficient values, since uniforms change between draws.
    bool match_matrix(const Id* result, Id (&coeff)[4][4], Id (&v)[4]) {
        for (unsigned row = 0; row < 4; ++row) {
            Id sum = result[row];
            for (unsigned k = 4; k--;) {
                Id product = sum;
                if (k) {
                    const auto& add = nodes[sum];
                    if (add.op != Op::kAdd) return false;
                    product = add.args[0];
                    sum = add.args[1];
                }
                if (k == 3 && constant(product)) {
                    coeff[k][row] = product;
                    if (row && v[k]) return false;
                    continue;
                }
                const auto& mul = nodes[product];
                if (mul.op != Op::kMul || !constant(mul.args[0])) return false;
                if (row && v[k] != mul.args[1]) return false;
                v[k] = mul.args[1];
                if (!v[k]) return false;
                coeff[k][row] = mul.args[0];
            }
        }
        return true;
    }

    bool matrix_position() {
        // A separate model transform often feeds both a varying and the
        // clip position. Match both stages without changing their order.
        Id outer[4]{}, inner[4]{};
        if (!match_matrix(position, transform, outer)) return false;
        two_stage = nodes[outer[0]].ref.file != File::kAttr;
        if (two_stage && (!outer[3] || !match_matrix(outer, model, inner))) return false;
        const auto& v = two_stage ? inner : outer;
        implicit_w = !v[3];
        transform_input = nodes[v[0]].ref.index;
        for (unsigned k = 0; k < (implicit_w ? 3u : 4u); ++k) {
            const auto input = nodes[v[k]].ref;
            if (input.file != File::kAttr || input.lane != k || input.index != transform_input) return false;
        }
        return true;
    }

    bool projective() const {
        return matrix && (nodes[transform[0][3]].range.lo != 0 || nodes[transform[1][3]].range.lo != 0 ||
                          nodes[transform[2][3]].range.lo != 0);
    }

    // Independent z and w intervals lose their correlation under perspective.
    // Check each packed position before submission, including indexed draws
    // and the original (non-provoking) bank of flat-shaded primitives.
    bool prove_matrix(const mali::Inputs& in) {
        if (!matrix || in.attribs != attribs || in.data.empty() || in.data.size() % (4 * attribs)) return false;
        typedef float Vec __attribute__((vector_size(16)));
        typedef uint32_t Bits __attribute__((vector_size(16)));
        auto magnitude = [](Vec x) {
            return __builtin_bit_cast(Vec, __builtin_bit_cast(Bits, x) & 0x7fffffffu);
        };
        Vec m[4], first[4]{};
        for (unsigned k = 0; k < 4; ++k)
            for (unsigned row = 0; row < 4; ++row) {
                m[k][row] = nodes[transform[k][row]].range.lo;
                if (two_stage) first[k][row] = nodes[model[k][row]].range.lo;
            }
        const Vec scale{viewport.w / 2, viewport.h / 2, 0, 0};
        const Vec center{viewport.x + scale[0] - origin_x, viewport.y + scale[1] - origin_y, 0, 0};
        Vec low{4096, 4096, 0, 0}, high{-4096, -4096, 0, 0};
        // Check varying inputs as well, but avoid collecting unrelated
        // extrema or re-evaluating intervals for a perspective matrix.
        Bits invalid{};
        for (unsigned i = 0; i < in.data.size(); i += 4 * attribs) {
            const float* base = in.data.data() + i;
            for (unsigned j = 0; j < lanes; j += 4) {
                Bits b;
                __builtin_memcpy(&b, base + j, 16);
                invalid |= __builtin_bit_cast(Bits, (b & 0x7f800000u) == 0x7f800000u);
            }
            const float* v = base + 4 * transform_input;
            Vec pos{v[0], v[1], v[2], implicit_w ? 1.0f : v[3]};
            auto apply = [&](const Vec* columns, Vec& error) {
                const Vec a = columns[0] * pos[0], b = columns[1] * pos[1];
                const Vec c = columns[2] * pos[2], d = columns[3] * pos[3];
                pos = ((a + b) + c) + d;
                error = (magnitude(a) + magnitude(b) + magnitude(c) + magnitude(d)) * 0x1p-19f;
            };
            Vec error, previous{};
            if (two_stage) apply(first, previous);
            apply(m, error);
            // Propagate the first transform's absolute rounding error
            // through the second, even when terms cancel.
            if (two_stage)
                for (unsigned k = 0; k < 4; ++k) error += magnitude(m[k]) * (2 * previous[k]);
            const Vec p = pos;
            const float w = p[3] - error[3];
            if (!(w > 0.00001f && p[2] - error[2] >= (half ? 0 : -w) && p[2] + error[2] <= w)) return false;
            const float inv = 1 / w;
            // Keep both screen axes in the same vector as the matrix
            // result. Reject unordered bounds even if a later vertex
            // produces a finite extremum.
            const Vec q = p * inv;
            const Vec margin = (error + magnitude(q) * (2 * error[3])) * inv;
            const Vec xy = q * scale + center;
            const Vec pad = margin * magnitude(scale) + 1.0f / 1024;
            const Vec lo = xy - pad, hi = xy + pad;
            const auto inside = (lo > -4096.0f) & (hi < 4096.0f);
            invalid |= __builtin_bit_cast(Bits, ~inside) & Bits{~0u, ~0u, 0, 0};
            low = lo < low ? lo : low;
            high = hi > high ? hi : high;
        }
        bounds[0] = {low[0], high[0]};
        bounds[1] = {low[1], high[1]};
        return !(invalid[0] | invalid[1] | invalid[2] | invalid[3]);
    }

    bool prove(const AttributeBounds& in) {
        if (in.attribs != attribs) return false;
        for (unsigned i = 0; i < lanes; ++i)
            nodes[attrs[i / 4][i % 4]].range = in.channels[i];
        for (unsigned i = 0; i < nproof; ++i) {
            auto& v = nodes[proof[i]];
            v.range = range(v);
            if (!(v.range.lo > -1e30f && v.range.hi < 1e30f)) return false;
        }
        const auto w = nodes[position[3]].range, z = nodes[position[2]].range;
        if (!(w.lo > 0.00001f && z.lo >= (half ? 0 : -w.lo) && z.hi <= w.lo)) return false;
        for (unsigned k = 0; k < 3; ++k) {
            const auto r = nodes[window[k]].range;
            if (k < 2) bounds[k] = r;
            if (!(r.lo > -4096 && r.hi < 4096)) return false;
        }
        return true;
    }

    bool compile_multi(const gpu::pipe::State& st, const AttributeBounds& in, const ir::Io* inputs,
                       unsigned ninputs, bool flat, const gpu::pipe::Rect& area, unsigned flat_mask = ~0u) {
        return specialize(st, inputs, ninputs, flat, area, flat_mask) && prove(in);
    }

    bool compile(const gpu::pipe::State& st, const AttributeBounds& in, const ir::Io& input,
                 bool flat, const gpu::pipe::Rect& area) {
        return compile_multi(st, in, &input, 1u, flat, area);
    }

    bool build(const gpu::pipe::State& st, const gpu::pipe::Rect& area) {
        const auto* pos = position;
        used_inputs = 0;
        nbindings = 0;
        __builtin_memset(temps, 0, sizeof(temps));
        __builtin_memset(outputs, 0, sizeof(outputs));
        failed = false;
        count = nwords = 0;
        program = {};
        literal(0);
        for (unsigned i = 0; i < lanes; ++i)
            attrs[i / 4][i % 4] = node({Op::kMov, {}, attr(i / 4, i % 4), {}, 0, false});
        if (!translate(st)) return false;
        for (unsigned k = 0; k < 4; ++k)
            if (pos[k] == UINT16_MAX || nodes[pos[k]].predicate) return false;
        for (unsigned v = 0; v < nvaryings; ++v) {
            for (unsigned k = 0; k < 4; ++k)
                if (varyings[v][k] == UINT16_MAX || nodes[varyings[v][k]].predicate) return false;
        }
        if (!window_uniforms(st, area, true)) return false;
        const Id iw = calc(Op::kRcp, pos[3]);
        for (unsigned k = 0; k < 3; ++k) {
            Id v = calc(Op::kMul, pos[k], iw);
            window[k] = calc(Op::kAdd, calc(Op::kMul, v, window_scale[k]), window_center[k]);
        }
        window[3] = iw;
        if (failed || !export4(window, 0, 0)) return false;
        for (unsigned v = 0; v < nvaryings; ++v) {
            if (!export4(varyings[v], 1u + v, (provoking & (1u << v)) ? lanes / 4 : 0)) return false;
        }
        return !failed;
    }
};

} // namespace fb::gp
