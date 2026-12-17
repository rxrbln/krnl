// Shader IR clean-up after GLSL lowering: folding, copy propagation, dead code removal, temp compaction
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/glsl/internal.h"

namespace gpu::shader::glsl {
namespace {

bool is_ctl(Op op) { return op_info(op).cls == OpClass::kCtl; }
bool is_dp(Op op) { return op == Op::kDp2 || op == Op::kDp3 || op == Op::kDp4; }
bool componentwise(Op op) {
    const OpClass c = op_info(op).cls;
    return (c == OpClass::kF || c == OpClass::kI || c == OpClass::kAny) && !is_dp(op);
}

// Components of a source read by an instruction
uint8_t read_mask(const Inst& in, const Src& s) {
    uint8_t r = 0;
    if (componentwise(in.op)) {
        for (uint8_t c = 0; c < 4; ++c)
            if (in.dst.mask & (1u << c)) r |= static_cast<uint8_t>(1u << swz_comp(s.swizzle, c));
    } else {
        const uint8_t n = in.op == Op::kDp2 ? 2 : in.op == Op::kDp3 ? 3 : 4;
        for (uint8_t c = 0; c < n; ++c) r |= static_cast<uint8_t>(1u << swz_comp(s.swizzle, c));
    }
    return r;
}

struct Opt {
    Module& m;
    Vec<uint32_t> arr_of;   // temp -> array index or kNone
    Vec<uint32_t> defs, def_at, uses, use_at;
    Vec<uint8_t> rmask, rel_use;
    Vec<uint32_t> blk_end;  // per instruction: end of its innermost structured block
    Vec<uint8_t> arr_read;

    explicit Opt(Module& mod) : m(mod) {}

    uint32_t nsrc(const Inst& in) const {
        if (in.op == Op::kKill && in.src[0].file == File::kNone) return 0;
        return op_info(in.op).srcs;
    }

    void analyze() {
        const uint32_t nt = m.temps;
        arr_of.clear(), arr_of.resize(nt);
        for (uint32_t& a : arr_of) a = kNone;
        for (uint32_t a = 0; a < m.arrays.size(); ++a)
            for (uint32_t k = 0; k < m.arrays[a].len; ++k) arr_of[m.arrays[a].first + k] = a;
        defs.clear(), defs.resize(nt), def_at.clear(), def_at.resize(nt);
        uses.clear(), uses.resize(nt), use_at.clear(), use_at.resize(nt);
        rmask.clear(), rmask.resize(nt), rel_use.clear(), rel_use.resize(nt);
        arr_read.clear(), arr_read.resize(m.arrays.size());
        blk_end.clear(), blk_end.resize(m.code.size());
        Vec<uint32_t> open; // instruction indices of block starts awaiting their end
        Vec<uint32_t> starts;
        for (uint32_t i = 0; i < m.code.size(); ++i) {
            const Inst& in = m.code[i];
            if (in.op == Op::kElse || in.op == Op::kEndIf || in.op == Op::kEndLoop) {
                if (!starts.empty()) {
                    for (uint32_t j = starts.back(); j < i; ++j)
                        if (blk_end[j] == kNone - 1) blk_end[j] = i;
                    starts.pop();
                }
            }
            blk_end[i] = kNone - 1;
            if (in.op == Op::kIf || in.op == Op::kElse || in.op == Op::kLoop) starts.push(i + 1);
            for (uint32_t s = 0; s < nsrc(in); ++s) {
                const Src& sr = in.src[s];
                if (sr.rel != kNoRel) rel_use[sr.rel] = 1, ++uses[sr.rel], rmask[sr.rel] |= static_cast<uint8_t>(1u << sr.rel_comp);
                if (sr.file != File::kTemp) continue;
                if (arr_of[sr.index] != kNone && sr.rel != kNoRel) arr_read[arr_of[sr.index]] = 1;
                rmask[sr.index] |= read_mask(in, sr);
                ++uses[sr.index], use_at[sr.index] = i;
            }
            if (in.dst.rel != kNoRel) rel_use[in.dst.rel] = 1, ++uses[in.dst.rel], rmask[in.dst.rel] |= static_cast<uint8_t>(1u << in.dst.rel_comp);
            if (in.dst.file == File::kTemp && !is_ctl(in.op)) {
                if (in.dst.rel != kNoRel && arr_of[in.dst.index] != kNone) {
                    const TempArray& a = m.arrays[arr_of[in.dst.index]];
                    for (uint32_t k = 0; k < a.len; ++k) defs[a.first + k] += 2;
                } else {
                    ++defs[in.dst.index], def_at[in.dst.index] = i;
                }
            }
        }
        for (uint32_t& e : blk_end)
            if (e == kNone - 1) e = static_cast<uint32_t>(m.code.size());
        for (uint32_t a = 0; a < m.arrays.size(); ++a)
            if (arr_read[a])
                for (uint32_t k = 0; k < m.arrays[a].len; ++k) rmask[m.arrays[a].first + k] = kMaskAll;
    }

    // Repeated relative reads of the same element, with neither index nor array written in between, load once
    bool share_rel_reads() {
        struct Load {
            uint32_t at, tmp;
            uint8_t mask;
            Src src;
        };
        Vec<Load> loads;
        auto same = [](const Src& a, const Src& b) {
            return a.file == b.file && a.index == b.index && a.rel == b.rel && a.rel_comp == b.rel_comp && a.buf == b.buf;
        };
        auto relative = [&](const Src& sr) {
            return sr.rel != kNoRel && ((sr.file == File::kTemp && arr_of[sr.index] != kNone) || sr.file == File::kConst);
        };
        auto clobbers = [&](const Inst& in, const Src& sr) {
            if (is_ctl(in.op) || in.dst.file != File::kTemp) return false;
            if (in.dst.index == sr.rel && in.dst.rel == kNoRel && (in.dst.mask >> sr.rel_comp & 1u)) return true;
            return sr.file == File::kTemp && arr_of[in.dst.index] == arr_of[sr.index];
        };
        // Visits the sources equal to key from i to the end of i's block; nested loops that clobber end the walk
        auto walk = [&](uint32_t i, const Src& key, auto&& fn) {
            int depth = 0;
            for (uint32_t j = i; j < m.code.size(); ++j) {
                Inst& in = m.code[j];
                if (j > i) {
                    if ((in.op == Op::kElse || in.op == Op::kEndIf || in.op == Op::kEndLoop) && depth-- == 0) return;
                    if (in.op == Op::kLoop)
                        for (uint32_t k = j + 1, d = 0; k < m.code.size(); ++k) {
                            if (m.code[k].op == Op::kLoop) ++d;
                            else if (m.code[k].op == Op::kEndLoop && d-- == 0) break;
                            if (clobbers(m.code[k], key)) return;
                        }
                    if (in.op == Op::kIf || in.op == Op::kLoop || in.op == Op::kElse) ++depth;
                }
                for (uint32_t s = 0; s < nsrc(in); ++s)
                    if (same(in.src[s], key)) fn(in, in.src[s]);
                if (clobbers(in, key)) return;
            }
        };
        for (uint32_t i = 0; i < m.code.size(); ++i)
            for (uint32_t s0 = 0; s0 < nsrc(m.code[i]); ++s0) {
                const Src key = m.code[i].src[s0];
                if (!relative(key)) continue;
                uint32_t n = 0;
                uint8_t mask = 0;
                walk(i, key, [&](const Inst& in, const Src& sr) { ++n, mask |= read_mask(in, sr); });
                if (n < 2) continue;
                const Load l{i, m.temps, mask, key};
                if (!loads.push(l)) return false;
                ++m.temps;
                walk(i, key, [&](const Inst&, Src& sr) { sr.file = File::kTemp, sr.index = l.tmp, sr.rel = kNoRel, sr.buf = 0; });
            }
        if (loads.empty()) return false;
        Vec<Inst> code;
        if (!code.reserve(m.code.size() + loads.size())) return false;
        for (uint32_t i = 0, l = 0; i < m.code.size(); ++i) {
            for (; l < loads.size() && loads[l].at == i; ++l) {
                Inst mv;
                mv.op = Op::kMov;
                mv.dst.file = File::kTemp, mv.dst.index = loads[l].tmp, mv.dst.mask = loads[l].mask;
                mv.src[0] = loads[l].src, mv.src[0].swizzle = kSwzId, mv.src[0].neg = mv.src[0].abs = false;
                code.push(mv);
            }
            code.push(m.code[i]);
        }
        m.code = static_cast<Vec<Inst>&&>(code);
        return true;
    }

    // Arrays nothing addresses relatively any more are plain temps
    bool drop_arrays() {
        Vec<uint8_t> rel;
        if (!rel.resize(m.arrays.size())) return false;
        for (uint8_t& r : rel) r = 0;
        for (const Inst& in : m.code) {
            for (uint32_t s = 0; s < nsrc(in); ++s)
                if (in.src[s].file == File::kTemp && in.src[s].rel != kNoRel && arr_of[in.src[s].index] != kNone) rel[arr_of[in.src[s].index]] = 1;
            if (!is_ctl(in.op) && in.dst.file == File::kTemp && in.dst.rel != kNoRel && arr_of[in.dst.index] != kNone) rel[arr_of[in.dst.index]] = 1;
        }
        uint32_t n = 0;
        for (uint32_t a = 0; a < m.arrays.size(); ++a)
            if (rel[a]) m.arrays[n++] = m.arrays[a];
        if (n == m.arrays.size()) return false;
        m.arrays.resize(n);
        return true;
    }

    static bool foldable(Op op) {
        const OpClass c = op_info(op).cls;
        return (c == OpClass::kF || c == OpClass::kI || c == OpClass::kAny) && op != Op::kDdx && op != Op::kDdy && !is_interp(op);
    }

    // An ALU op on immediates only becomes "MOV dst, imm"
    bool fold_inst(Inst& in) {
        const OpClass c = op_info(in.op).cls;
        if (!foldable(in.op) || in.op == Op::kMov) return false;
        uint32_t s[3][4] = {};
        for (uint32_t i = 0; i < nsrc(in); ++i) {
            const Src& sr = in.src[i];
            if (sr.file != File::kImm || sr.rel != kNoRel) return false;
            for (uint8_t k = 0; k < 4; ++k) {
                uint32_t x = m.imm[sr.index * 4 + swz_comp(sr.swizzle, k)];
                if (c == OpClass::kF || (in.op == Op::kSel && i > 0)) {
                    if (sr.abs) x &= 0x7fffffffu;
                    if (sr.neg) x ^= 0x80000000u;
                }
                s[i][k] = x;
            }
        }
        uint32_t r[4];
        if (!eval_alu(in, s, r)) return false;
        const Dst d = in.dst;
        in = Inst{};
        in.op = Op::kMov, in.dst = d, in.dst.sat = false;
        in.src[0] = msrc(m.imm_u(r[0], r[1], r[2], r[3]));
        return true;
    }

    bool fold_consts() {
        bool changed = false;
        for (Inst& in : m.code) changed |= fold_inst(in);
        return changed;
    }

    // Per temp component constants along the code (structured control flow merged): sources reading only known
    // components become immediates, and what then folds is folded
    bool propagate() {
        const size_t n = size_t{m.temps} * 4;
        Vec<uint32_t> val, saved;
        Vec<uint8_t> known, kn_saved;
        struct Frame {
            Op op;
            uint32_t at;     // first state of the frame in saved / kn_saved
            bool has_else;
        };
        Vec<Frame> frames;
        if (!val.resize(n) || !known.resize(n)) return false;
        for (uint8_t& k : known) k = 0;
        auto push_state = [&]() {
            const uint32_t at = static_cast<uint32_t>(saved.size());
            saved.append(val.data(), n), kn_saved.append(known.data(), n);
            return at;
        };
        auto forget = [&](uint32_t t, uint8_t mask) {
            for (uint8_t c = 0; c < 4; ++c)
                if (mask & (1u << c)) known[size_t{t} * 4 + c] = 0;
        };
        // Components the instruction writes become unknown (relative writes: the whole array)
        auto clobber = [&](const Inst& in) {
            if (is_ctl(in.op) || in.dst.file != File::kTemp) return;
            if (in.dst.rel != kNoRel && arr_of[in.dst.index] != kNone) {
                const TempArray& a = m.arrays[arr_of[in.dst.index]];
                for (uint32_t k = 0; k < a.len; ++k) forget(a.first + k, kMaskAll);
            } else {
                forget(in.dst.index, in.dst.mask);
            }
        };
        bool changed = false;
        for (uint32_t i = 0; i < m.code.size(); ++i) {
            Inst& in = m.code[i];
            switch (in.op) {
            case Op::kIf: {
                // a known condition keeps one arm without the branch
                const Src& cs = in.src[0];
                const size_t ca = size_t{cs.index} * 4 + swz_comp(cs.swizzle, 0);
                const bool imm = cs.file == File::kImm && cs.rel == kNoRel;
                if (imm || (cs.file == File::kTemp && cs.rel == kNoRel && arr_of[cs.index] == kNone && known[ca])) {
                    const bool taken = (imm ? m.imm[cs.index * 4 + swz_comp(cs.swizzle, 0)] : val[ca]) != 0;
                    uint32_t els = kNone, end = i;
                    for (uint32_t depth = 0; ++end < m.code.size();) {
                        const Op o = m.code[end].op;
                        if (o == Op::kIf) ++depth;
                        else if (o == Op::kEndIf && !depth--) break;
                        else if (o == Op::kElse && !depth) els = end;
                    }
                    if (end >= m.code.size()) return changed;
                    const uint32_t from = taken ? (els == kNone ? end : els) : i, to = taken ? end : (els == kNone ? end : els);
                    for (uint32_t j = from; j <= to; ++j) m.code[j] = Inst{};
                    in = Inst{}, m.code[end] = Inst{};
                    changed = true;
                    continue;
                }
                frames.push({Op::kIf, push_state(), false});
                break;
            }
            case Op::kElse:
                if (frames.empty()) return changed;
                frames.back().has_else = true;
                for (size_t k = 0; k < n; ++k) { // the then state goes into the frame, the state before the IF comes back
                    const uint32_t v = saved[frames.back().at + k];
                    const uint8_t kv = kn_saved[frames.back().at + k];
                    saved[frames.back().at + k] = val[k], kn_saved[frames.back().at + k] = known[k];
                    val[k] = v, known[k] = kv;
                }
                break;
            case Op::kEndIf: {
                if (frames.empty()) return changed;
                const uint32_t at = frames.back().at;
                for (size_t k = 0; k < n; ++k)
                    if (!kn_saved[at + k] || saved[at + k] != val[k]) known[k] = 0;
                saved.resize(at), kn_saved.resize(at), frames.pop();
                break;
            }
            case Op::kLoop:
            case Op::kEndLoop: {
                // components written in the loop are unknown on entry and after it
                uint32_t depth = 0, j = i;
                if (in.op == Op::kEndLoop)
                    for (depth = 1; j > 0 && depth; --j)
                        depth += m.code[j - 1].op == Op::kEndLoop ? 1 : m.code[j - 1].op == Op::kLoop ? -1 : 0;
                for (depth = 0; j < m.code.size(); ++j) {
                    const Op o = m.code[j].op;
                    depth += o == Op::kLoop ? 1 : o == Op::kEndLoop ? -1 : 0;
                    clobber(m.code[j]);
                    if (!depth) break;
                }
                break;
            }
            default:
                break;
            }
            // relative accesses with a known index become direct ones; temp arrays read 0 out of range, writes drop
            auto rel_known = [&](uint32_t rel, uint8_t rc, int64_t& v) {
                if (rel == kNoRel || !known[size_t{rel} * 4 + (rc & 3)]) return false;
                v = static_cast<int32_t>(val[size_t{rel} * 4 + (rc & 3)]);
                return true;
            };
            int64_t off = 0;
            for (uint32_t s = 0; s < nsrc(in); ++s) {
                Src& sr = in.src[s];
                if (!rel_known(sr.rel, sr.rel_comp, off)) continue;
                const int64_t at = int64_t{sr.index} + off;
                if (sr.file == File::kTemp && arr_of[sr.index] != kNone) {
                    const TempArray& a = m.arrays[arr_of[sr.index]];
                    if (at >= a.first && at < int64_t{a.first} + a.len) sr.index = static_cast<uint32_t>(at), sr.rel = kNoRel, changed = true;
                    else if (foldable(in.op)) {
                        const bool ng = sr.neg, ab = sr.abs;
                        sr = msrc(m.imm_u(0, 0, 0, 0)), sr.neg = ng, sr.abs = ab, changed = true;
                    }
                } else if (sr.file == File::kConst) {
                    for (const ConstBuf& cb : m.cbufs)
                        if (cb.binding == sr.buf && at >= 0 && at < int64_t{cb.vec4s})
                            sr.index = static_cast<uint32_t>(at), sr.rel = kNoRel, changed = true;
                }
            }
            if (!is_ctl(in.op) && in.dst.file == File::kTemp && arr_of[in.dst.index] != kNone &&
                rel_known(in.dst.rel, in.dst.rel_comp, off)) {
                const TempArray& a = m.arrays[arr_of[in.dst.index]];
                const int64_t at = int64_t{in.dst.index} + off;
                if (at >= a.first && at < int64_t{a.first} + a.len) {
                    in.dst.index = static_cast<uint32_t>(at), in.dst.rel = kNoRel, changed = true;
                } else if (foldable(in.op)) {
                    in = Inst{}, changed = true;
                    continue;
                }
            }
            if (foldable(in.op))
                for (uint32_t s = 0; s < nsrc(in); ++s) {
                    Src& sr = in.src[s];
                    if (sr.file != File::kTemp || sr.rel != kNoRel) continue;
                    const uint8_t rd = read_mask(in, sr);
                    bool all = true;
                    for (uint8_t c = 0; c < 4; ++c)
                        if ((rd & (1u << c)) && !known[size_t{sr.index} * 4 + c]) all = false;
                    if (!all) continue;
                    uint32_t l[4] = {};
                    for (uint8_t k = 0; k < 4; ++k) {
                        const size_t at = size_t{sr.index} * 4 + swz_comp(sr.swizzle, k);
                        if (known[at]) l[k] = val[at];
                    }
                    const Src o = sr;
                    sr = msrc(m.imm_u(l[0], l[1], l[2], l[3]));
                    sr.neg = o.neg, sr.abs = o.abs;
                    changed = true;
                }
            changed |= fold_inst(in);
            clobber(in);
            if (in.op == Op::kMov && in.dst.file == File::kTemp && in.dst.rel == kNoRel && !in.dst.sat &&
                in.src[0].file == File::kImm && in.src[0].rel == kNoRel && !in.src[0].neg &&
                !in.src[0].abs)
                for (uint8_t c = 0; c < 4; ++c)
                    if (in.dst.mask & (1u << c)) {
                        const size_t at = size_t{in.dst.index} * 4 + c;
                        known[at] = 1, val[at] = m.imm[in.src[0].index * 4 + swz_comp(in.src[0].swizzle, c)];
                    }
        }
        return changed;
    }

    static uint8_t compose(uint8_t outer, uint8_t inner) {
        uint8_t c[4];
        for (uint8_t i = 0; i < 4; ++i) c[i] = swz_comp(outer, swz_comp(inner, i));
        return swz(c[0], c[1], c[2], c[3]);
    }

    // Forward: single-def "MOV t, x" replaced by x in all dominated uses
    bool forward() {
        bool changed = false;
        for (uint32_t d = 0; d < m.code.size(); ++d) {
            Inst& mv = m.code[d];
            if (mv.op != Op::kMov || mv.dst.file != File::kTemp || mv.dst.rel != kNoRel || mv.dst.sat) continue;
            const uint32_t t = mv.dst.index;
            const Src x = mv.src[0];
            if (defs[t] != 1 || arr_of[t] != kNone || x.rel != kNoRel || x.neg || x.abs) continue;
            if (x.file == File::kTemp && (x.index == t || defs[x.index] != 1 || arr_of[x.index] != kNone || def_at[x.index] >= d))
                continue;
            if (rel_use[t] && x.file != File::kTemp) continue;
            if (x.file == File::kOutput) continue;
            const uint32_t end = blk_end[d];
            bool ok = true;
            for (uint32_t j = 0; j < m.code.size() && ok; ++j) {
                const Inst& u = m.code[j];
                for (uint32_t s = 0; s < nsrc(u); ++s) {
                    const Src& sr = u.src[s];
                    const bool hit = (sr.file == File::kTemp && sr.index == t) || sr.rel == t;
                    if (!hit) continue;
                    if (j <= d || j > end) ok = false;
                    if (sr.file == File::kTemp && sr.index == t && (read_mask(u, sr) & ~mv.dst.mask)) ok = false;
                }
                if (u.dst.rel == t && (j <= d || j > end)) ok = false;
            }
            if (!ok) continue;
            for (uint32_t j = d + 1; j <= end && j < m.code.size(); ++j) {
                Inst& u = m.code[j];
                for (uint32_t s = 0; s < nsrc(u); ++s) {
                    Src& sr = u.src[s];
                    if (sr.rel == t) sr.rel = x.index, sr.rel_comp = swz_comp(x.swizzle, sr.rel_comp);
                    if (sr.file == File::kTemp && sr.index == t) {
                        const bool n = sr.neg, a = sr.abs;
                        const uint8_t sw = sr.swizzle;
                        sr = x;
                        sr.swizzle = compose(x.swizzle, sw);
                        sr.neg = n, sr.abs = a;
                    }
                }
                if (u.dst.rel == t) u.dst.rel = x.index, u.dst.rel_comp = swz_comp(x.swizzle, u.dst.rel_comp);
            }
            mv.op = Op::kNop, mv.dst = Dst{}, mv.src[0] = Src{};
            changed = true;
            analyze();
        }
        return changed;
    }

    bool touches(const Inst& in, const Dst& d) const {
        auto same = [&](File f, uint32_t idx, uint32_t rel) {
            if (f != d.file) return false;
            if (f == File::kTemp && arr_of[idx] != kNone && arr_of[d.index] != kNone) return arr_of[idx] == arr_of[d.index];
            return idx == d.index || rel != kNoRel || d.rel != kNoRel;
        };
        for (uint32_t s = 0; s < nsrc(in); ++s)
            if (same(in.src[s].file, in.src[s].index, in.src[s].rel)) return true;
        if (!is_ctl(in.op) && same(in.dst.file, in.dst.index, in.dst.rel)) return true;
        if (d.rel != kNoRel && in.dst.file == File::kTemp && in.dst.index == d.rel) return true;
        return false;
    }

    // Backward: "op t, ...; MOV x, t" with t used once becomes "op x, ..."
    bool backward() {
        bool changed = false;
        for (uint32_t u = 0; u < m.code.size(); ++u) {
            Inst& mv = m.code[u];
            if (mv.op != Op::kMov) continue;
            const Src s = mv.src[0];
            if (s.file != File::kTemp || s.rel != kNoRel || s.neg || s.abs) continue;
            const uint32_t t = s.index;
            if (defs[t] != 1 || uses[t] != 1 || arr_of[t] != kNone || rel_use[t] || def_at[t] >= u) continue;
            const uint32_t d = def_at[t];
            Inst& df = m.code[d];
            if (is_ctl(df.op) || df.dst.rel != kNoRel || df.dst.mask != mv.dst.mask) continue;
            if (op_info(df.op).cls == OpClass::kMem && mv.dst.file != File::kTemp) continue;
            bool ident = true;
            for (uint8_t c = 0; c < 4; ++c)
                if ((mv.dst.mask & (1u << c)) && swz_comp(s.swizzle, c) != c) ident = false;
            if (!ident) continue;
            if (mv.dst.sat && op_info(df.op).cls != OpClass::kF) continue;
            bool clear = true;
            for (uint32_t j = d + 1; j < u && clear; ++j)
                if (is_ctl(m.code[j].op) || touches(m.code[j], mv.dst)) clear = false;
            if (!clear) continue;
            const bool sat = df.dst.sat || mv.dst.sat;
            df.dst = mv.dst;
            df.dst.sat = sat;
            mv = Inst{};
            changed = true;
            analyze();
        }
        return changed;
    }

    bool dce() {
        bool changed = false;
        for (Inst& in : m.code) {
            if (is_ctl(in.op) || in.dst.file != File::kTemp) continue;
            const uint32_t t = in.dst.index;
            if (in.op == Op::kAtomG || in.op == Op::kAtomS || in.op == Op::kAtomImg) { // has to run anyway
                continue;
            }
            if (in.dst.rel != kNoRel) {
                if (arr_of[t] == kNone) continue;
                const TempArray& a = m.arrays[arr_of[t]];
                uint8_t read = 0;
                for (uint32_t k = 0; k < a.len; ++k) read |= rmask[a.first + k];
                if (!(read & in.dst.mask)) in = Inst{}, changed = true;
                continue;
            }
            const uint8_t live = in.dst.mask & rmask[t];
            if (!live) {
                in = Inst{};
                changed = true;
            } else if (live != in.dst.mask) {
                in.dst.mask = live;
                changed = true;
            }
        }
        return changed;
    }

    // Lanes the instruction reads of an immediate source all equal v (float ops: after neg / abs)
    bool imm_is(const Inst& in, uint32_t i, uint32_t v) const {
        const Src& sr = in.src[i];
        if (sr.file != File::kImm || sr.rel != kNoRel || !componentwise(in.op)) return false;
        const bool fl = op_info(in.op).cls == OpClass::kF || (in.op == Op::kSel && i > 0);
        for (uint8_t k = 0; k < 4; ++k) {
            if (!(in.dst.mask & (1u << k))) continue;
            uint32_t x = m.imm[sr.index * 4 + swz_comp(sr.swizzle, k)];
            if (fl && sr.abs) x &= 0x7fffffffu;
            if (fl && sr.neg) x ^= 0x80000000u;
            if (x != v) return false;
        }
        return true;
    }
    // Every lane read of an immediate condition is nonzero (1), zero (0), or mixed / not an immediate (-1)
    int imm_truth(const Inst& in, uint32_t i) const {
        const Src& sr = in.src[i];
        if (sr.file != File::kImm || sr.rel != kNoRel) return -1;
        int t = -2;
        for (uint8_t k = 0; k < 4; ++k)
            if (in.dst.mask & (1u << k)) {
                const int b = m.imm[sr.index * 4 + swz_comp(sr.swizzle, k)] != 0;
                if (t != -2 && t != b) return -1;
                t = b;
            }
        return t < 0 ? -1 : t;
    }
    static bool same_src(const Src& a, const Src& b) {
        return a.file == b.file && a.swizzle == b.swizzle && a.neg == b.neg && a.abs == b.abs && a.buf == b.buf &&
               a.index == b.index && a.rel == b.rel && (a.rel == kNoRel || a.rel_comp == b.rel_comp);
    }
    static void to_mov(Inst& in, const Src& s) {
        const Dst d = in.dst;
        const bool exact = in.exact;
        in = Inst{};
        in.op = Op::kMov, in.dst = d, in.src[0] = s, in.exact = exact;
    }

    // Division and remainder by immediate powers of two 2^k <= 2^30 (per lane) as shifts and masks, truncating like the
    // IR: signed ones add the bias (x >> 31) & (2^k - 1) first
    bool div_pow2() {
        Vec<Inst> code;
        bool changed = false;
        for (uint32_t i = 0; i < m.code.size(); ++i) {
            const Inst in = m.code[i];
            const bool sgn = in.op == Op::kIDiv || in.op == Op::kIMod;
            uint32_t k[4] = {}, ok = sgn || in.op == Op::kUDiv || in.op == Op::kUMod;
            const Src x = in.src[0], d = in.src[1];
            ok = ok && d.file == File::kImm && d.rel == kNoRel && !x.neg && !x.abs && !d.neg && !d.abs;
            for (uint8_t c = 0; c < 4 && ok; ++c) {
                if (!(in.dst.mask & (1u << c))) continue;
                const uint32_t v = m.imm[d.index * 4 + swz_comp(d.swizzle, c)];
                ok = v && !(v & (v - 1)) && (!sgn || v <= 1u << 30);
                k[c] = ok ? static_cast<uint32_t>(__builtin_ctz(v)) : 0;
            }
            if (!ok) {
                if (changed && !code.push(in)) return false;
                continue;
            }
            if (!changed) {
                changed = true;
                if (!code.append(m.code.data(), i)) return false;
            }
            auto emit = [&](Op op, const Dst& dst, const Src& a, const Src& b) {
                Inst n;
                n.op = op, n.dst = dst, n.src[0] = a, n.src[1] = b, n.exact = in.exact;
                code.push(n);
            };
            const uint32_t lo[4] = {(1u << k[0]) - 1, (1u << k[1]) - 1, (1u << k[2]) - 1, (1u << k[3]) - 1};
            const Src mask = msrc(m.imm_u(lo[0], lo[1], lo[2], lo[3])), shift = msrc(m.imm_u(k[0], k[1], k[2], k[3]));
            if (!sgn) {
                emit(in.op == Op::kUDiv ? Op::kUShr : Op::kAnd, in.dst, x, in.op == Op::kUDiv ? shift : mask);
                continue;
            }
            const Dst t = rdst(m.temps, in.dst.mask);
            const Src ts = rsrc(m.temps++);
            emit(Op::kIShr, t, x, msrc(m.imm_u(31, 31, 31, 31)));
            emit(Op::kAnd, t, ts, mask);
            emit(Op::kIAdd, t, x, ts);
            if (in.op == Op::kIDiv) {
                emit(Op::kIShr, in.dst, ts, shift);
            } else {
                emit(Op::kAnd, t, ts, msrc(m.imm_u(~lo[0], ~lo[1], ~lo[2], ~lo[3])));
                emit(Op::kISub, in.dst, x, ts);
            }
        }
        if (!changed || code.failed()) return false;
        m.code = static_cast<Vec<Inst>&&>(code);
        return true;
    }

    // Exact algebraic identities (IEEE signed zero, infinities and NaN; integers wrap): x * 1, x + -0.0, mad by 1,
    // min / max / sel of one value, integer identities. x + 0.0 and x * 0.0 are not exact and stay.
    bool simplify() {
        constexpr uint32_t kOne = 0x3f800000u, kMinusOne = 0xbf800000u, kMinusZero = 0x80000000u;
        bool changed = false;
        for (Inst& in : m.code) {
            const Src a = in.src[0], b = in.src[1], c = in.src[2];
            const Inst orig = in;
            // integer ops ignore float modifiers, which a MOV would apply
            if (op_info(in.op).cls == OpClass::kI && (a.neg || a.abs || b.neg || b.abs)) continue;
            const uint32_t zero = 0;
            bool done = true;
            switch (in.op) {
            case Op::kMul:
                if (imm_is(in, 1, kOne)) to_mov(in, a);
                else if (imm_is(in, 0, kOne)) to_mov(in, b);
                else if (imm_is(in, 1, kMinusOne)) to_mov(in, neg(a));
                else if (imm_is(in, 0, kMinusOne)) to_mov(in, neg(b));
                else done = false;
                break;
            case Op::kAdd:
                if (imm_is(in, 1, kMinusZero)) to_mov(in, a);
                else if (imm_is(in, 0, kMinusZero)) to_mov(in, b);
                else done = false;
                break;
            case Op::kMad:
                if (imm_is(in, 1, kOne) || imm_is(in, 1, kMinusOne)) {
                    const bool n = imm_is(in, 1, kMinusOne);
                    in.op = Op::kAdd, in.src[0] = n ? neg(a) : a, in.src[1] = c, in.src[2] = Src{};
                } else if (imm_is(in, 0, kOne) || imm_is(in, 0, kMinusOne)) {
                    const bool n = imm_is(in, 0, kMinusOne);
                    in.op = Op::kAdd, in.src[0] = n ? neg(b) : b, in.src[1] = c, in.src[2] = Src{};
                } else if (imm_is(in, 2, kMinusZero)) {
                    in.op = Op::kMul, in.src[2] = Src{};
                } else {
                    done = false;
                }
                break;
            case Op::kMin:
            case Op::kMax:
            case Op::kIMin:
            case Op::kIMax:
            case Op::kUMin:
            case Op::kUMax:
            case Op::kAnd:
            case Op::kOr:
                if (same_src(a, b)) to_mov(in, a);
                else if (in.op == Op::kAnd && (imm_is(in, 1, ~0u) || imm_is(in, 0, ~0u))) to_mov(in, imm_is(in, 1, ~0u) ? a : b);
                else if (in.op == Op::kAnd && (imm_is(in, 1, 0) || imm_is(in, 0, 0))) to_mov(in, msrc(m.imm_u(0, 0, 0, 0)));
                else if (in.op == Op::kOr && (imm_is(in, 1, 0) || imm_is(in, 0, 0))) to_mov(in, imm_is(in, 1, 0) ? a : b);
                else done = false;
                break;
            case Op::kSel:
                if (same_src(b, c)) to_mov(in, b);
                else if (!a.neg && !a.abs && imm_truth(in, 0) == 1) to_mov(in, b);
                else if (!a.neg && !a.abs && imm_truth(in, 0) == 0) to_mov(in, c);
                else done = false;
                break;
            case Op::kIAdd:
            case Op::kXor:
                if (imm_is(in, 1, zero)) to_mov(in, a);
                else if (imm_is(in, 0, zero)) to_mov(in, b);
                else if (in.op == Op::kXor && same_src(a, b)) to_mov(in, msrc(m.imm_u(0, 0, 0, 0)));
                else done = false;
                break;
            case Op::kISub:
                if (imm_is(in, 1, zero)) to_mov(in, a);
                else if (same_src(a, b)) to_mov(in, msrc(m.imm_u(0, 0, 0, 0)));
                else done = false;
                break;
            case Op::kIMul:
                if (imm_is(in, 1, 1)) to_mov(in, a);
                else if (imm_is(in, 0, 1)) to_mov(in, b);
                else if (imm_is(in, 1, 0) || imm_is(in, 0, 0)) to_mov(in, msrc(m.imm_u(0, 0, 0, 0)));
                else done = false;
                break;
            case Op::kShl:
            case Op::kIShr:
            case Op::kUShr: {
                bool none = b.file == File::kImm && b.rel == kNoRel;
                for (uint8_t k = 0; k < 4 && none; ++k)
                    if (in.dst.mask & (1u << k)) none = (m.imm[b.index * 4 + swz_comp(b.swizzle, k)] & 31) == 0;
                if (none) to_mov(in, a);
                else done = false;
                break;
            }
            default:
                done = false;
                break;
            }
            // ir.h leaves neg / abs to float ops: no MOV that would need them
            if (done && in.op == Op::kMov && (in.src[0].neg || in.src[0].abs)) in = orig, done = false;
            changed |= done;
        }
        return changed;
    }

    bool peephole() {
        bool changed = false;
        Vec<uint32_t> idx; // non-nop instruction indices
        for (uint32_t i = 0; i < m.code.size(); ++i)
            if (m.code[i].op != Op::kNop) idx.push(i);
        for (uint32_t k = 0; k + 1 < idx.size(); ++k) {
            Inst& a = m.code[idx[k]];
            Inst& b = m.code[idx[k + 1]];
            if ((a.op == Op::kIf && b.op == Op::kEndIf)) {
                a = Inst{}, b = Inst{}, changed = true, ++k;
            } else if (a.op == Op::kElse && b.op == Op::kEndIf) {
                a = Inst{}, changed = true;
            } else if (a.op == Op::kLoop && b.op == Op::kBreak && k + 2 < idx.size() && m.code[idx[k + 2]].op == Op::kEndLoop) {
                a = Inst{}, b = Inst{}, m.code[idx[k + 2]] = Inst{}, changed = true, k += 2;
            }
        }
        return changed;
    }

    void compact_code() {
        size_t w = 0;
        for (size_t i = 0; i < m.code.size(); ++i)
            if (m.code[i].op != Op::kNop) m.code[w++] = m.code[i];
        m.code.resize(w);
    }

    // Drops immediates no longer referenced after folding
    void compact_imms() {
        const uint32_t ni = static_cast<uint32_t>(m.imm.size() / 4);
        Vec<uint32_t> map;
        map.resize(ni);
        for (uint32_t& x : map) x = kNone;
        for (const Inst& in : m.code)
            for (uint32_t s = 0; s < nsrc(in); ++s)
                if (in.src[s].file == File::kImm && in.src[s].index < ni) map[in.src[s].index] = 0;
        uint32_t n = 0;
        for (uint32_t i = 0; i < ni; ++i) {
            if (map[i] == kNone) continue;
            for (uint32_t k = 0; k < 4; ++k) m.imm[n * 4 + k] = m.imm[i * 4 + k];
            map[i] = n++;
        }
        m.imm.resize(n * 4);
        for (Inst& in : m.code)
            for (uint32_t s = 0; s < nsrc(in); ++s)
                if (in.src[s].file == File::kImm) in.src[s].index = map[in.src[s].index];
    }
};

} // namespace

void optimize(Module& m) {
    Opt o(m);
    for (int iter = 0; iter < 16; ++iter) {
        bool changed = o.fold_consts();
        o.analyze();
        changed |= o.propagate();
        if (o.drop_arrays()) changed = true, o.analyze();
        if (o.share_rel_reads()) changed = true, o.analyze();
        changed |= o.forward();
        changed |= o.backward();
        o.analyze();
        changed |= o.dce();
        changed |= o.simplify();
        changed |= o.div_pow2();
        changed |= o.peephole();
        o.compact_code();
        if (!changed) break;
    }
    (void)compact_temps(m); // on failure the module keeps its numbering
    o.compact_imms();
}

} // namespace gpu::shader::glsl
