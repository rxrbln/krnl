// Draw-constant branch elimination for straight-line fragment backends
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#pragma once

#include "core/shader/ir.h"

namespace gpu::shader {

// Resolve one flat lane across a direct vertex-to-fragment link. The
// caller must still prove one value for the entire draw, not one triangle.
inline bool flat_attribute(const Module& vs, const Io& input, unsigned component,
                           unsigned& location, unsigned& lane) {
    if (vs.stage != Stage::kVertex || input.sem != Sem::kGeneric || input.interp != Interp::kFlat ||
        component >= 4 || !(input.mask & (1u << component))) return false;
    bool found = false;
    for (const auto& ins : vs.code) {
        if (op_info(ins.op).cls == OpClass::kCtl && ins.op != Op::kNop) return false;
        const auto& d = ins.dst;
        if (d.file != File::kOutput || !(d.mask & (1u << component))) continue;
        const auto& out = vs.outputs[d.index];
        if (out.sem != input.sem || out.index != input.index) continue;
        const auto& s = ins.src[0];
        if (found || ins.op != Op::kMov || d.sat || d.rel != kNoRel ||
            s.file != File::kInput || s.rel != kNoRel || s.abs || s.neg) return false;
        const auto& attr = vs.inputs[s.index];
        lane = swz_comp(s.swizzle, component);
        if (attr.sem != Sem::kGeneric || !(attr.mask & (1u << lane))) return false;
        location = attr.index;
        found = true;
    }
    return found;
}

// Specialize a validated module for this draw only. read(src, lane, bits)
// returns true for immutable raw bits at a flat input or uniform lane.
// The returned module has compacted inputs (same semantic and index).
// On false discard the scratch result and run the original shader.
template<class Read>
bool specialize_fragment(const Module& in, Module& out, Read read) {
    constexpr unsigned max_temps = 32, max_depth = 32;
    if (&in == &out || in.stage != Stage::kFragment || in.temps > max_temps || in.code.size() > 512 ||
        !in.arrays.empty() || !in.sbufs.empty() || !in.images.empty() || per_sample(in)) return false;
    bool branches = false;
    for (const auto& i : in.code) {
        if (is_double(i.op) || (i.op == Op::kRet && &i != &in.code.back())) return false;
        branches |= i.op == Op::kIf || i.op == Op::kLoop;
    }
    if (!branches) return false;

    struct Known { uint32_t bits[4]; uint8_t mask; };
    Known t[max_temps]{};
    auto value = [&](const Src& s, unsigned channel, uint32_t& bits) {
        if (s.neg || s.abs || s.rel != kNoRel) return false;
        const unsigned lane = swz_comp(s.swizzle, channel);
        switch (s.file) {
        case File::kImm: bits = in.imm[4 * s.index + lane]; return true;
        case File::kTemp:
            if (!(t[s.index].mask & (1u << lane))) return false;
            bits = t[s.index].bits[lane];
            return true;
        case File::kInput:
            if (in.inputs[s.index].interp != Interp::kFlat) return false;
            [[fallthrough]];
        case File::kConst: return read(s, lane, bits);
        default: return false;
        }
    };

    // Take at most eight back edges across all loops. Unrolling is legal
    // only when every invocation agrees about the path to each back
    // edge and break. Unknown branches must prove completely dead.
    constexpr unsigned max_edges = 8, max_expanded = 512;
    enum Scope : uint8_t { Take, Skip, Dead, Unknown, Loop };
    Scope scope[max_depth + 1]{};
    unsigned depth = 0, back_edges = 0;
    uint16_t loop[max_depth + 1]{};
    bool changed = false;
    out.code.clear();
    for (unsigned pc = 0; pc < in.code.size(); ++pc) {
        if (out.code.size() >= max_expanded) return false;
        auto i = in.code[pc];
        auto& top = scope[depth];
        const bool skip = top == Skip || top == Dead;
        if (i.op == Op::kIf || i.op == Op::kLoop) {
            if (depth == max_depth) return false;
            auto& next = scope[++depth];
            uint32_t cond;
            if (skip) next = Dead;
            else if (i.op == Op::kLoop) { next = Loop; loop[depth] = pc; }
            else if (value(i.src[0], 0, cond)) {
                next = cond ? Take : Skip;
                changed = true;
            } else {
                next = Unknown;
                if (!out.code.push(i)) return false;
            }
            continue;
        }
        if (i.op == Op::kElse || i.op == Op::kEndIf) {
            if (top == Unknown) {
                for (auto& r : t) r.mask = 0;
                if (i.op == Op::kEndIf && !out.code.push(i)) return false;
            } else if (top != Dead) top = top == Take ? Skip : Take;
            if (i.op == Op::kEndIf) --depth;
            continue;
        }
        if (i.op == Op::kEndLoop) {
            if (!skip) {
                if (++back_edges > max_edges) return false;
                pc = loop[depth];
            } else --depth;
            continue;
        }
        if (skip || i.op == Op::kNop) continue;
        if (i.op == Op::kBreak || i.op == Op::kCont) {
            unsigned d = depth;
            while (d && scope[d] == Take) --d;
            if (scope[d] != Loop) return false;
            if (i.op == Op::kCont) {
                if (++back_edges > max_edges) return false;
                depth = d;
                pc = loop[d];
            } else while (d <= depth) scope[d++] = Dead;
            changed = true;
            continue;
        }
        if (i.dst.rel != kNoRel || op_info(i.op).cls == OpClass::kMem) return false;
        for (unsigned s = 0; s < op_info(i.op).srcs; ++s) {
            auto& a = i.src[s];
            if (a.rel == kNoRel) continue;
            if (a.file != File::kConst || !(t[a.rel].mask & (1u << a.rel_comp))) return false;
            const int64_t index = int64_t{a.index} + int32_t(t[a.rel].bits[a.rel_comp]);
            bool valid = false;
            for (auto& b : in.cbufs) if (a.buf == b.binding && index >= 0 && index < b.vec4s) valid = true;
            if (!valid) return false;
            a.index = uint32_t(index);
            a.rel = kNoRel;
            a.rel_comp = 0;
        }
        if (!out.code.push(i)) return false;
        if (i.dst.file != File::kTemp) continue;

        // Evaluate only integer control expressions. Read every source
        // before committing the masked destination (including swizzles).
        Known next = t[i.dst.index];
        next.mask &= ~i.dst.mask;
        for (unsigned c = 0; c < 4 && !i.dst.sat; ++c) {
            if (!(i.dst.mask & (1u << c))) continue;
            const auto op = i.op;
            if (op != Op::kMov && op != Op::kNot && op != Op::kIEq && op != Op::kINe &&
                op != Op::kULt && op != Op::kUGe && op != Op::kAnd && op != Op::kShl &&
                op != Op::kIAdd && op != Op::kIMul) break;
            uint32_t a, b;
            if (!value(i.src[0], c, a)) continue;
            if (op == Op::kNot) a = ~a;
            else if (op != Op::kMov) {
                if (!value(i.src[1], c, b)) continue;
                switch (op) {
                case Op::kIEq: a = 0u - unsigned(a == b); break;
                case Op::kINe: a = 0u - unsigned(a != b); break;
                case Op::kULt: a = 0u - unsigned(a < b); break;
                case Op::kUGe: a = 0u - unsigned(a >= b); break;
                case Op::kIAdd: a += b; break;
                case Op::kIMul: a *= b; break;
                case Op::kShl: a <<= b & 31u; break;
                case Op::kAnd: a &= b; break;
                default: continue;
                }
            }
            next.bits[c] = a;
            next.mask |= 1u << c;
        }
        t[i.dst.index] = next;
    }
    if (!changed || !out.copy_header(in)) return false;

    // Temps can have been recycled by the frontend. Walk backwards to
    // remove the dead definitions of branch conditions before packing
    // inputs. Any observable instruction in an unknown arm still needs
    // a real branch, so decline rather than executing both arms.
    uint8_t live[max_temps]{}, inputs[kMaxIo]{};
    out.temps = 0;
    for (size_t pc = out.code.size(); pc;) {
        auto& i = out.code[--pc];
        if (i.op == Op::kEndIf) { ++depth; i = {}; continue; }
        if (i.op == Op::kIf) { --depth; i = {}; continue; }
        const auto& d = i.dst;
        if (d.file == File::kTemp) {
            if (!(live[d.index] & d.mask)) { i = {}; continue; }
            live[d.index] &= ~d.mask;
            if (d.index >= out.temps) out.temps = d.index + 1;
        }
        if (depth) return false;
        for (unsigned k = 0; k < op_info(i.op).srcs; ++k) {
            const auto& s = i.src[k];
            if (s.file == File::kInput) inputs[s.index] = 1;
            if (s.file != File::kTemp) continue;
            for (unsigned c = 0; c < 4; ++c) live[s.index] |= 1u << swz_comp(s.swizzle, c);
            if (s.index >= out.temps) out.temps = s.index + 1;
        }
    }
    unsigned count = 0;
    for (unsigned k = 0; k < in.inputs.size(); ++k) {
        if (!inputs[k]) continue;
        inputs[k] = count;
        out.inputs[count++] = in.inputs[k];
    }
    out.inputs.resize(count);
    count = 0;
    for (auto& i : out.code) {
        if (i.op == Op::kNop) continue;
        for (unsigned k = 0; k < op_info(i.op).srcs; ++k) {
            auto& s = i.src[k];
            if (s.file == File::kInput) s.index = inputs[s.index];
        }
        out.code[count++] = i;
    }
    out.code.resize(count);
    return !out.failed();
}

} // namespace gpu::shader
