// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI / GFX9 wave64) shader IR analysis, register allocation, and ISA encoding
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-gcn/gcn_cg_internal.h"

namespace fb::gcn::cg {

// --- analysis before selection ---

// Temp components written only at the top level by moves of uniform values (immediates, constants, uniform temps)
void find_uniform(Cg& g) {
    const uint32_t n = g.ir.temps * 4u;
    for (uint32_t i = 0; i < n; ++i) g.uniform[i] = g.temp_arr[i / 4u] < 0 ? 1 : 0;
    for (bool changed = true; changed;) {
        changed = false;
        int32_t depth = 0;
        for (const S::Inst& ins : g.ir.code) {
            if (ins.op == S::Op::kIf || ins.op == S::Op::kLoop) ++depth;
            if (ins.op == S::Op::kEndIf || ins.op == S::Op::kEndLoop) --depth;
            const S::Dst& d = ins.dst;
            if (d.file != S::File::kTemp || d.index >= g.ir.temps) continue;
            const uint8_t dm = S::double_result(ins.op) ? S::double_words(d.mask) : d.mask;
            for (uint8_t c = 0; c < 4; ++c) {
                if (!((dm >> c) & 1u) || !g.uniform[d.index * 4u + c]) continue;
                bool u = ins.op == S::Op::kMov && depth == 0 && !d.sat && d.rel == S::kNoRel;
                const S::Src& s = ins.src[0];
                if (u) {
                    const uint8_t sc = S::swz_comp(s.swizzle, c);
                    u = !s.neg && !s.abs && s.rel == S::kNoRel &&
                        (s.file == S::File::kImm || s.file == S::File::kConst ||
                         (s.file == S::File::kTemp && g.uniform[s.index * 4u + sc]));
                }
                if (!u) g.uniform[d.index * 4u + c] = 0, changed = true;
            }
        }
    }
}

// Temp arrays with relative accesses live in scratch: per lane, 16 bytes per temp, then a dummy vec4
bool find_arrays(Cg& g) {
    for (uint32_t t = 0; t < g.ir.temps; ++t) g.temp_arr[t] = -1;
    auto mark = [&](uint32_t index, uint32_t rel) {
        if (rel == S::kNoRel) return true;
        for (const S::TempArray& a : g.ir.arrays) {
            if (index < a.first || index >= a.first + a.len) continue;
            if (g.temp_arr[a.first] >= 0) return true;
            const ScrArray sa{a.first, a.len, g.scratch_lane};
            if (!g.arrays.push(sa)) return false;
            for (uint32_t t = a.first; t < a.first + a.len; ++t) g.temp_arr[t] = static_cast<int32_t>(g.arrays.size() - 1);
            g.scratch_lane += a.len * 16u;
            return true;
        }
        return false;
    };
    for (const S::Inst& ins : g.ir.code) {
        if (ins.dst.file == S::File::kTemp && !mark(ins.dst.index, ins.dst.rel)) return false;
        for (const S::Src& s : ins.src)
            if (s.file == S::File::kTemp && !mark(s.index, s.rel)) return false;
    }
    if (!g.arrays.empty()) g.dummy_off = g.scratch_lane, g.scratch_lane += 16u;
    return true;
}


namespace {

// --- liveness and register allocation ---

uint32_t def_of(const MInst& m) { return m.d.k == Opd::kReg ? m.d.v : kNone; }
template <class F> void for_uses(const MInst& m, F f) {
    for (const Opd& o : m.s)
        if (o.k == Opd::kReg) f(o.v);
    if ((m.fl & kFDefReads) && m.d.k == Opd::kReg) f(m.d.v);
}

struct Bits {
    Vec<uint32_t> w;
    size_t words = 0;
    bool init(size_t rows, size_t n) {
        words = (n + 31) / 32;
        if (!w.resize(rows * words)) return false;
        for (uint32_t& x : w) x = 0;
        return true;
    }
    uint32_t* row(size_t r) { return w.data() + r * words; }
};
inline void bset(uint32_t* b, uint32_t i) { b[i / 32] |= 1u << (i % 32); }
inline void bclr(uint32_t* b, uint32_t i) { b[i / 32] &= ~(1u << (i % 32)); }

struct Alloc {
    Cg& g;
    uint32_t s_limit = 0, v_limit = 256;
    Vec<uint32_t> start, end;
    Vec<uint32_t> entry; // live-in bits of the entry block
    Bits lin, lout;      // live-in and live-out bits per block
    // VGPR groups hold each register from its first def to its last read: [cstart, cend] at cbase[v] + k
    Vec<uint32_t> cbase, cstart, cend;
    bool split(uint32_t v) const {
        const VReg& r = g.regs[v];
        return r.rc == Rc::kV && r.size > 1 && r.size <= 32 && r.fixed < 0 && !(r.flags & kRegWhole);
    }
    // memory instructions read and write groups whole from their first register, as do VALU ops on doubles (pairs);
    // the others one register
    static bool whole_op(const MInst& m, const Opd& o) {
        return !o.off && (m.k == Mk::kMimg || m.k == Mk::kMubuf || m.k == Mk::kSmrd ||
                          (m.k == Mk::kValu && m.op >= static_cast<uint16_t>(VOp::kCvtI32F64)));
    }
    Vec<int32_t> phys;
    Vec<uint8_t> spilled;
    Vec<uint32_t> hint;
    uint32_t v_used = 0, s_used = 0;
    // spill state across rounds
    Vec<int32_t> slot;   // V spill slot per vreg
    Vec<int32_t> lane;   // S spill lane per vreg
    uint32_t nslots = 0, nlanes = 0;
    Vec<uint32_t> lane_regs;

    explicit Alloc(Cg& c) : g(c) {}

    uint32_t blk_end(uint32_t b) const {
        return b + 1 < g.blk_start.size() ? g.blk_start[b + 1] : static_cast<uint32_t>(g.code.size());
    }

    bool liveness() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size()), nb = static_cast<uint32_t>(g.blk_start.size());
        const uint32_t npos = static_cast<uint32_t>(g.code.size()) * 2u + 2u;
        if (!start.resize(nv) || !end.resize(nv)) return false;
        for (uint32_t v = 0; v < nv; ++v) start[v] = kNone, end[v] = 0;
        // successor lists
        Vec<uint32_t> sfirst, slist;
        if (!sfirst.resize(nb + 1) || !slist.resize(g.edges.size())) return false;
        for (uint32_t& x : sfirst) x = 0;
        for (const Edge& e : g.edges) ++sfirst[e.from + 1];
        for (uint32_t b = 0; b < nb; ++b) sfirst[b + 1] += sfirst[b];
        {
            Vec<uint32_t> fill;
            if (!fill.copy_from(sfirst)) return false;
            for (const Edge& e : g.edges) slist[fill[e.from]++] = e.to;
        }
        Bits& in = lin;
        Bits& out = lout;
        if (!in.init(nb, nv) || !out.init(nb, nv)) return false;
        Vec<uint32_t> live;
        if (!live.resize(in.words)) return false;
        auto whole = [&](uint32_t v) { return (g.regs[v].flags & kRegWhole) != 0; };
        auto transfer = [&](uint32_t b) {
            for (size_t i = 0; i < in.words; ++i) live[i] = out.row(b)[i];
            for (uint32_t i = blk_end(b); i-- > g.blk_start[b];) {
                const MInst& m = g.code[i];
                const uint32_t d = def_of(m);
                if (d != kNone && !(m.fl & kFDefReads)) bclr(live.data(), d);
                for_uses(m, [&](uint32_t u) { bset(live.data(), u); });
            }
        };
        for (bool changed = true; changed;) {
            changed = false;
            for (uint32_t b = nb; b-- > 0;) {
                uint32_t* o = out.row(b);
                for (uint32_t k = sfirst[b]; k < sfirst[b + 1]; ++k) {
                    const uint32_t* si = in.row(slist[k]);
                    for (size_t i = 0; i < in.words; ++i) o[i] |= si[i];
                }
                transfer(b);
                uint32_t* ib = in.row(b);
                for (size_t i = 0; i < in.words; ++i)
                    if (ib[i] != live[i]) ib[i] = live[i], changed = true;
            }
        }
        if (!entry.resize(in.words)) return false;
        for (size_t i = 0; nb && i < in.words; ++i) entry[i] = in.row(0)[i];
        // intervals: use at i ends at 2i, def at i starts at 2i + 1 (2i when it must not overlap its sources)
        auto widen = [&](uint32_t v, uint32_t s, uint32_t e) {
            if (start[v] == kNone || s < start[v]) start[v] = s;
            if (e > end[v]) end[v] = e;
        };
        for (uint32_t b = 0; b < nb; ++b) {
            const uint32_t f = g.blk_start[b], e = blk_end(b);
            if (f == e) continue;
            for (size_t w = 0; w < in.words; ++w) {
                for (uint32_t x = out.row(b)[w]; x; x &= x - 1) {
                    const uint32_t v = static_cast<uint32_t>(w * 32 + __builtin_ctz(x));
                    widen(v, 2u * (e - 1u) + 1u, 2u * (e - 1u) + 1u);
                }
                for (uint32_t x = in.row(b)[w]; x; x &= x - 1) {
                    const uint32_t v = static_cast<uint32_t>(w * 32 + __builtin_ctz(x));
                    widen(v, 2u * f, 2u * f);
                }
            }
            for (uint32_t i = f; i < e; ++i) {
                const MInst& m = g.code[i];
                for_uses(m, [&](uint32_t u) { widen(u, 2u * i, 2u * i); });
                const uint32_t d = def_of(m);
                if (d != kNone) {
                    const uint32_t p = (m.fl & kFEarly) ? 2u * i : 2u * i + 1u;
                    widen(d, p, p);
                }
            }
        }
        for (uint32_t v = 0; v < nv; ++v)
            if (whole(v) || g.regs[v].fixed >= 0) {
                if (start[v] == kNone && !whole(v)) continue;
                if (whole(v)) start[v] = 0, end[v] = npos;
                else start[v] = 0; // hardware inputs are defined at entry
            }
        return group_liveness();
    }

    bool group_liveness() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size()), nb = static_cast<uint32_t>(g.blk_start.size());
        if (!cbase.resize(nv + 1)) return false;
        cbase[0] = 0;
        for (uint32_t v = 0; v < nv; ++v) cbase[v + 1] = cbase[v] + (split(v) ? g.regs[v].size : 0u);
        if (!cstart.resize(cbase[nv]) || !cend.resize(cbase[nv])) return false;
        for (uint32_t k = 0; k < cbase[nv]; ++k) cstart[k] = kNone, cend[k] = 0;
        auto widen = [&](uint32_t v, const MInst* m, const Opd* o, uint32_t p) {
            if (!split(v)) return;
            const bool all = !m || whole_op(*m, *o);
            for (uint32_t k = all ? 0u : o->off; k < (all ? g.regs[v].size : o->off + 1u); ++k) {
                uint32_t& a = cstart[cbase[v] + k];
                uint32_t& e = cend[cbase[v] + k];
                if (a == kNone || p < a) a = p;
                if (p > e) e = p;
            }
        };
        for (uint32_t b = 0; b < nb; ++b) {
            const uint32_t f = g.blk_start[b], e = blk_end(b);
            if (f == e) continue;
            for (size_t w = 0; w < lout.words; ++w) {
                for (uint32_t x = lout.row(b)[w]; x; x &= x - 1)
                    widen(static_cast<uint32_t>(w * 32 + __builtin_ctz(x)), nullptr, nullptr, 2u * (e - 1u) + 1u);
                for (uint32_t x = lin.row(b)[w]; x; x &= x - 1)
                    widen(static_cast<uint32_t>(w * 32 + __builtin_ctz(x)), nullptr, nullptr, 2u * f);
            }
            for (uint32_t i = f; i < e; ++i) {
                const MInst& m = g.code[i];
                for (const Opd& o : m.s)
                    if (o.k == Opd::kReg) widen(o.v, &m, &o, 2u * i);
                if (m.d.k != Opd::kReg) continue;
                if (m.fl & kFDefReads) widen(m.d.v, &m, &m.d, 2u * i);
                widen(m.d.v, &m, &m.d, (m.fl & kFEarly) ? 2u * i : 2u * i + 1u);
            }
        }
        for (uint32_t v = 0; v < nv; ++v)
            for (uint32_t k = cbase[v]; k < cbase[v + 1] && start[v] != kNone; ++k)
                if (cstart[k] == kNone) cstart[k] = start[v], cend[k] = end[v];
        return true;
    }

    // Copy coalescing: the ends of VGPR copies become one vreg when they do not interfere (Chaitin: neither is live
    // at a def of the other, copies between them aside), on the logical CFG as VGPR writes follow exec
    static constexpr uint32_t kCoalesceWork = 4096; // liveness queries per attempted merge
    bool coalesce() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size()), nc = static_cast<uint32_t>(g.code.size());
        auto ok_reg = [&](uint32_t v) {
            const VReg& r = g.regs[v];
            return r.rc == Rc::kV && r.size == 1 && r.fixed < 0 && start[v] != kNone &&
                   !(r.flags & (kRegWhole | kRegRemat | kRegDemote));
        };
        auto cand = [&](const MInst& m) {
            return m.k == Mk::kCopy && m.d.k == Opd::kReg && m.s[0].k == Opd::kReg && !m.d.off && !m.s[0].off &&
                   !m.s[0].mods && m.d.v != m.s[0].v && ok_reg(m.d.v) && ok_reg(m.s[0].v);
        };
        uint32_t ncand = 0;
        for (const MInst& m : g.code) ncand += cand(m);
        if (!ncand) return true;
        // occurrences per vreg in code order, one per instruction: position, use and def bits
        struct Occ {
            uint32_t pos;
            uint8_t fl;
        };
        constexpr uint8_t kUse = 1, kDef = 2;
        Vec<uint32_t> first, cnt, blk_of, parent, next, tail, ndef, nmem;
        Vec<Occ> occ;
        if (!first.resize(nv + 1) || !cnt.resize(nv) || !blk_of.resize(nc) || !parent.resize(nv) || !next.resize(nv) ||
            !tail.resize(nv) || !ndef.resize(nv) || !nmem.resize(nv))
            return false;
        for (uint32_t b = 0; b < g.blk_start.size(); ++b)
            for (uint32_t i = g.blk_start[b]; i < blk_end(b); ++i) blk_of[i] = b;
        auto each = [](const MInst& m, auto f) {
            for (const Opd& o : m.s)
                if (o.k == Opd::kReg) f(o.v, kUse);
            if (m.d.k == Opd::kReg) f(m.d.v, static_cast<uint8_t>(kDef | ((m.fl & kFDefReads) ? kUse : 0)));
        };
        for (const MInst& m : g.code) each(m, [&](uint32_t v, uint8_t) { ++first[v + 1]; });
        for (uint32_t v = 0; v < nv; ++v) first[v + 1] += first[v];
        if (!occ.resize(first[nv])) return false;
        for (uint32_t i = 0; i < nc; ++i)
            each(g.code[i], [&](uint32_t v, uint8_t fl) {
                Occ* l = &occ[first[v]];
                if (cnt[v] && l[cnt[v] - 1].pos == i) l[cnt[v] - 1].fl |= fl;
                else l[cnt[v]++] = {i, fl};
            });
        for (uint32_t v = 0; v < nv; ++v) {
            parent[v] = tail[v] = v, next[v] = kNone, nmem[v] = 1, ndef[v] = 0;
            for (uint32_t k = 0; k < cnt[v]; ++k) ndef[v] += (occ[first[v] + k].fl & kDef) != 0;
        }
        auto find = [&](uint32_t v) {
            while (parent[v] != v) v = parent[v] = parent[parent[v]];
            return v;
        };
        // first occurrence of v after position j (nullptr: none)
        auto after = [&](uint32_t v, uint32_t j) -> const Occ* {
            const Occ *lo = &occ[first[v]], *hi = lo + cnt[v];
            while (lo < hi) {
                const Occ* m = lo + (hi - lo) / 2;
                if (m->pos <= j) lo = m + 1;
                else hi = m;
            }
            return lo < &occ[first[v]] + cnt[v] ? lo : nullptr;
        };
        auto live_after = [&](uint32_t v, uint32_t j) {
            const uint32_t b = blk_of[j];
            const Occ* o = after(v, j);
            if (o && o->pos < blk_end(b)) return (o->fl & kUse) != 0;
            return (lout.row(b)[v / 32u] >> (v % 32u) & 1u) != 0;
        };
        auto reads = [&](uint32_t v, uint32_t j) {
            const Occ* o = j ? after(v, j - 1) : (cnt[v] ? &occ[first[v]] : nullptr);
            return o && o->pos == j && (o->fl & kUse);
        };
        // some member of class x live at a def of a member of class y, copies from x aside
        auto hits = [&](uint32_t x, uint32_t y) {
            for (uint32_t c = y; c != kNone; c = next[c])
                for (uint32_t k = 0; k < cnt[c]; ++k) {
                    const Occ& o = occ[first[c] + k];
                    if (!(o.fl & kDef)) continue;
                    const MInst& m = g.code[o.pos];
                    if (m.k == Mk::kCopy && m.s[0].k == Opd::kReg && find(m.s[0].v) == x) continue;
                    for (uint32_t d = x; d != kNone; d = next[d])
                        if (live_after(d, o.pos) || ((m.fl & kFEarly) && reads(d, o.pos))) return true;
                }
            return false;
        };
        for (const MInst& m : g.code) {
            if (!cand(m)) continue;
            uint32_t a = find(m.d.v), b = find(m.s[0].v);
            if (a == b) continue;
            const uint64_t work = static_cast<uint64_t>(ndef[a]) * nmem[b] + static_cast<uint64_t>(ndef[b]) * nmem[a];
            if (work > kCoalesceWork || hits(a, b) || hits(b, a)) continue;
            if (nmem[a] < nmem[b]) {
                const uint32_t t = a;
                a = b, b = t;
            }
            parent[b] = a, next[tail[a]] = b, tail[a] = tail[b];
            nmem[a] += nmem[b], ndef[a] += ndef[b];
            g.regs[a].flags |= g.regs[b].flags & kRegSpill;
        }
        // rename to the class vregs and drop the copies that became identities
        Vec<MInst> out;
        Vec<uint32_t> nstart;
        if (!out.reserve(nc) || !nstart.resize(g.blk_start.size())) return false;
        uint32_t b = 0;
        for (uint32_t i = 0; i <= nc; ++i) {
            while (b < g.blk_start.size() && g.blk_start[b] == i) nstart[b++] = static_cast<uint32_t>(out.size());
            if (i == nc) break;
            MInst m = g.code[i];
            if (m.d.k == Opd::kReg) m.d.v = find(m.d.v);
            for (Opd& o : m.s)
                if (o.k == Opd::kReg) o.v = find(o.v);
            if (m.k == Mk::kCopy && same(m.d, m.s[0]) && !m.s[0].mods) continue;
            out.push(m);
        }
        if (out.failed()) return false;
        g.code = static_cast<Vec<MInst>&&>(out);
        for (uint32_t k = 0; k < nstart.size(); ++k) g.blk_start[k] = nstart[k];
        return true;
    }

    // Fixed registers overlapping [p, p + n) of class rc during [s, e]
    Vec<uint32_t> fixed_regs;
    bool fixed_conflict(Rc rc, uint32_t p, uint32_t n, uint32_t s, uint32_t e, uint32_t self) const {
        for (uint32_t v : fixed_regs) {
            const VReg& r = g.regs[v];
            if (v == self || r.rc != rc || start[v] == kNone) continue;
            const uint32_t f = static_cast<uint32_t>(r.fixed);
            if (f + r.size <= p || p + n <= f) continue;
            if (end[v] < s || e < start[v]) continue;
            return true;
        }
        return false;
    }

    // One linear scan; false with spilled set when registers ran out, ok cleared on failure. Registers of VGPR groups
    // are taken at their first def and given back after their last read, so a group can take over the registers of
    // the values copied into it and hand its results to the registers copied out of it.
    bool scan() {
        const uint32_t nv = static_cast<uint32_t>(g.regs.size());
        if (!phys.resize(nv) || !spilled.resize(nv) || !hint.resize(nv)) return g.ok = false;
        fixed_regs.clear();
        for (uint32_t v = 0; v < nv; ++v) {
            phys[v] = g.regs[v].fixed, spilled[v] = 0, hint[v] = kNone;
            if (g.regs[v].fixed >= 0 && !fixed_regs.push(v)) return g.ok = false;
        }
        // copies between single registers, out of and into groups
        struct GHint {
            uint32_t x;
            uint8_t k;
        };
        Vec<uint32_t> gfirst;
        Vec<GHint> glist;
        if (!gfirst.resize(nv + 1)) return g.ok = false;
        auto into = [&](const MInst& m) {
            return m.k == Mk::kCopy && m.d.k == Opd::kReg && split(m.d.v) && m.s[0].k == Opd::kReg && !m.s[0].off &&
                   g.regs[m.s[0].v].rc == Rc::kV && g.regs[m.s[0].v].size == 1;
        };
        for (const MInst& m : g.code) {
            if (m.k == Mk::kCopy && m.d.k == Opd::kReg && m.d.off == 0 && g.regs[m.d.v].size == 1 &&
                m.s[0].k == Opd::kReg && g.regs[m.s[0].v].rc == g.regs[m.d.v].rc)
                hint[m.d.v] = m.s[0].v | (static_cast<uint32_t>(m.s[0].off) << 24);
            if (into(m)) ++gfirst[m.d.v + 1];
        }
        for (uint32_t v = 0; v < nv; ++v) gfirst[v + 1] += gfirst[v];
        if (!glist.resize(gfirst[nv])) return g.ok = false;
        {
            Vec<uint32_t> fill;
            if (!fill.copy_from(gfirst)) return g.ok = false;
            for (const MInst& m : g.code)
                if (into(m)) glist[fill[m.d.v]++] = {m.s[0].v, m.d.off};
        }
        // order by start position (bucket sort)
        const uint32_t npos = static_cast<uint32_t>(g.code.size()) * 2u + 3u;
        Vec<uint32_t> first, order, relm;
        if (!first.resize(npos + 1) || !order.resize(nv) || !relm.resize(nv)) return g.ok = false;
        for (uint32_t& x : first) x = 0;
        uint32_t n = 0;
        for (uint32_t v = 0; v < nv; ++v)
            if (start[v] != kNone && g.regs[v].fixed < 0) ++first[start[v] + 1], ++n;
        for (uint32_t i = 0; i < npos; ++i) first[i + 1] += first[i];
        for (uint32_t v = 0; v < nv; ++v)
            if (start[v] != kNone && g.regs[v].fixed < 0) order[first[start[v]]++] = v;
        int32_t own_v[256], own_s[128], pend[256]; // pend: the group taking a VGPR when its owner gives it back
        for (int32_t& x : own_v) x = -1;
        for (int32_t& x : own_s) x = -1;
        for (int32_t& x : pend) x = -1;
        Vec<uint32_t> active;
        bool any_spill = false;
        auto cs = [&](uint32_t v, uint32_t k) { return split(v) ? cstart[cbase[v] + k] : start[v]; };
        auto ce = [&](uint32_t v, uint32_t k) { return split(v) ? cend[cbase[v] + k] : end[v]; };
        auto give = [&](uint32_t v, uint32_t k) {
            const uint32_t r = static_cast<uint32_t>(phys[v]) + k;
            if (g.regs[v].rc == Rc::kS) {
                own_s[r] = -1;
            } else if (own_v[r] == static_cast<int32_t>(v)) {
                own_v[r] = pend[r], pend[r] = -1;
            } else if (pend[r] == static_cast<int32_t>(v)) {
                pend[r] = -1;
            }
            relm[v] |= 1u << k;
        };
        auto release = [&](uint32_t v) {
            for (uint32_t k = 0; k < g.regs[v].size; ++k)
                if (!(relm[v] >> k & 1u)) give(v, k);
        };
        auto fits = [&](uint32_t v, uint32_t p) {
            const VReg& r = g.regs[v];
            const uint32_t limit = r.rc == Rc::kV ? v_limit : s_limit;
            const int32_t* own = r.rc == Rc::kV ? own_v : own_s;
            if (p % r.align || p + r.size > limit) return false;
            for (uint32_t k = 0; k < r.size; ++k) {
                const int32_t o = own[p + k];
                if (o < 0) continue;
                // a group may queue for a register given back before it writes it
                if (!split(v) || pend[p + k] >= 0) return false;
                const uint32_t ou = static_cast<uint32_t>(o);
                if (ce(ou, p + k - static_cast<uint32_t>(phys[ou])) >= cs(v, k)) return false;
            }
            return !fixed_conflict(r.rc, p, r.size, start[v], end[v], v);
        };
        auto place = [&](uint32_t v) -> int32_t {
            const VReg& r = g.regs[v];
            const uint32_t limit = r.rc == Rc::kV ? v_limit : s_limit;
            if (hint[v] != kNone) {
                const uint32_t hv = hint[v] & 0xFFFFFFu;
                if (hv < nv && phys[hv] >= 0 && !spilled[hv]) {
                    const uint32_t p = static_cast<uint32_t>(phys[hv]) + (hint[v] >> 24);
                    if (fits(v, p)) return static_cast<int32_t>(p);
                }
            }
            for (uint32_t i = gfirst[v]; i < gfirst[v + 1]; ++i) {
                const GHint& h = glist[i];
                if (phys[h.x] < static_cast<int32_t>(h.k) || spilled[h.x]) continue;
                const uint32_t p = static_cast<uint32_t>(phys[h.x]) - h.k;
                if (fits(v, p)) return static_cast<int32_t>(p);
            }
            for (uint32_t p = 0; p + r.size <= limit; p += r.align)
                if (fits(v, p)) return static_cast<int32_t>(p);
            return -1;
        };
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t v = order[i];
            for (uint32_t k = 0; k < active.size();) {
                const uint32_t a = active[k];
                for (uint32_t c = 0; c < g.regs[a].size; ++c)
                    if (!(relm[a] >> c & 1u) && ce(a, c) < start[v]) give(a, c);
                if (relm[a] == (g.regs[a].size >= 32 ? ~0u : (1u << g.regs[a].size) - 1u)) {
                    active[k] = active.back();
                    active.pop();
                } else {
                    ++k;
                }
            }
            const Rc rc = g.regs[v].rc;
            int32_t p = place(v);
            while (p < 0) {
                // spill the candidate whose interval reaches furthest
                uint32_t victim = kNone;
                auto cand = [&](uint32_t c) {
                    const VReg& r = g.regs[c];
                    return r.rc == rc && (r.flags & (kRegSpill | kRegRemat | kRegDemote)) && r.fixed < 0;
                };
                if (cand(v)) victim = v;
                uint32_t vk = kNone;
                for (uint32_t k = 0; k < active.size(); ++k) {
                    const uint32_t c = active[k];
                    if (cand(c) && (victim == kNone || end[c] > end[victim])) victim = c, vk = k;
                }
                if (victim == kNone) return g.ok = false;
                spilled[victim] = 1, any_spill = true;
                if (victim == v) break;
                release(victim);
                phys[victim] = -1;
                active[vk] = active.back();
                active.pop();
                p = place(v);
            }
            if (spilled[v]) continue;
            phys[v] = p;
            relm[v] = 0;
            int32_t* own = rc == Rc::kV ? own_v : own_s;
            for (uint32_t k = 0; k < g.regs[v].size; ++k) {
                const uint32_t r = static_cast<uint32_t>(p) + k;
                if (own[r] < 0) own[r] = static_cast<int32_t>(v);
                else pend[r] = static_cast<int32_t>(v);
            }
            if (!active.push(v)) return g.ok = false;
        }
        return !any_spill;
    }

    // Scratch V# and wave offset for spills, created on the first one
    void need_scratch(Vec<MInst>& pre0) {
        g.meta.uses_scratch = true;
        if (g.r_scr != kNone) return;
        g.r_scr = g.vreg(Rc::kS, 4, 4, kRegWhole);
        MInst m;
        m.k = Mk::kSmrd, m.op = kSmLoad4, m.d = R(g.r_scr), m.s[0] = R(g.r_tab), m.a = kGcnScratchDescDw * 4u;
        pre0.push(m);
        MInst w;
        w.k = Mk::kSopp, w.op = kPWait, w.a = 0x007Fu;
        pre0.push(w);
    }

    void spill_access(Vec<MInst>& out, bool store, Opd data, uint32_t byte) {
        Opd so = R(g.r_wave_off);
        if (byte >= 4096u) {
            const uint32_t t = g.vreg(Rc::kS);
            MInst a;
            a.k = Mk::kSop2, a.op = g.sop(kSAddU32), a.d = R(t), a.s[0] = so, a.s[1] = L(byte * 64u);
            out.push(a);
            so = R(t), byte = 0;
        }
        MInst m;
        m.k = Mk::kMubuf, m.op = g.sop(store ? kBufStore1 : kBufLoad1), m.a = byte;
        if (store) m.s[0] = data, m.fl = kFStore;
        else m.d = data, m.fl = kFEarly;
        m.s[2] = R(g.r_scr), m.s[3] = so;
        out.push(m);
        if (!store) {
            MInst w;
            w.k = Mk::kSopp, w.op = kPWait, w.a = 0x0F70u;
            out.push(w);
        }
    }

    uint32_t lane_reg(uint32_t l) {
        while (lane_regs.size() <= l / 64u) lane_regs.push(g.vreg(Rc::kV, 1, 1, kRegWhole));
        return lane_regs[l / 64u];
    }
    void lane_op(Vec<MInst>& out, bool write, uint32_t sreg, uint8_t off, uint32_t l) {
        MInst m;
        m.k = write ? Mk::kWritelane : Mk::kReadlane, m.a = l % 64u;
        if (write) m.d = R(lane_reg(l)), m.s[0] = R(sreg, off), m.fl = kFDefReads;
        else m.d = R(sreg, off), m.s[0] = R(lane_reg(l));
        out.push(m);
    }

    // Rewrites spilled registers: VGPRs to scratch slots, SGPRs to VGPR lanes, descriptors reloaded, uniform temps
    // demoted to VGPRs
    bool rewrite() {
        const uint32_t nv0 = static_cast<uint32_t>(g.regs.size());
        if (!slot.resize(nv0) || !lane.resize(nv0)) return false;
        Vec<uint8_t> sp;
        if (!sp.copy_from(spilled)) return false;
        bool any_mem = false;
        for (uint32_t v = 0; v < nv0; ++v) {
            if (!sp[v]) continue;
            VReg& r = g.regs[v];
            if (r.flags & kRegDemote) {
                r.rc = Rc::kV, r.flags = kRegSpill, sp[v] = 0;
                continue;
            }
            if (r.flags & kRegRemat) continue;
            any_mem = true;
            if (r.rc == Rc::kV) slot[v] = static_cast<int32_t>(nslots++);
            else lane[v] = static_cast<int32_t>(nlanes), nlanes += r.size;
        }
        Vec<MInst> pre0;
        bool vmem = false;
        for (uint32_t v = 0; v < nv0; ++v) vmem |= sp[v] && g.regs[v].rc == Rc::kV && !(g.regs[v].flags & kRegRemat);
        if (vmem) need_scratch(pre0);
        (void)any_mem;
        Vec<MInst> nc;
        Vec<uint32_t> nstart;
        if (!nstart.resize(g.blk_start.size())) return false;
        uint32_t b = 0;
        for (uint32_t i = 0; i <= g.code.size(); ++i) {
            while (b < g.blk_start.size() && g.blk_start[b] == i) {
                nstart[b] = static_cast<uint32_t>(nc.size());
                if (b == 0)
                    for (const MInst& m : pre0) nc.push(m);
                ++b;
            }
            if (i == g.code.size()) break;
            MInst m = g.code[i];
            Vec<MInst> post;
            // remat-spilled sources: reload the descriptor; memory-spilled: reload into a new register
            auto reload = [&](Opd& o) {
                if (o.k != Opd::kReg || o.v >= nv0 || !sp[o.v]) return;
                const uint32_t v = o.v;
                const VReg r = g.regs[v];
                const uint32_t t = g.vreg(r.rc, r.size, r.align);
                if (r.flags & kRegRemat) {
                    MInst ld = g.remat[r.remat];
                    ld.d = R(t);
                    nc.push(ld);
                    MInst w;
                    w.k = Mk::kSopp, w.op = kPWait, w.a = 0x007Fu;
                    nc.push(w);
                } else if (r.rc == Rc::kV) {
                    spill_access(nc, false, R(t), static_cast<uint32_t>(slot[v]) * 4u + g.scratch_lane);
                } else {
                    for (uint8_t k = 0; k < r.size; ++k) lane_op(nc, false, t, k, static_cast<uint32_t>(lane[v]) + k);
                }
                o.v = t;
            };
            const uint32_t d = def_of(m);
            const bool dspill = d != kNone && d < nv0 && sp[d];
            if (dspill && (g.regs[d].flags & kRegRemat)) continue; // the reloads replace the prologue load
            uint32_t dnew = kNone;
            if (dspill) {
                const VReg r = g.regs[d];
                dnew = g.vreg(r.rc, r.size, r.align);
                if (m.fl & kFDefReads) { // the old value is read too
                    Opd o = m.d;
                    reload(o);
                    MInst c;
                    c.k = Mk::kCopy;
                    for (uint8_t k = 0; k < r.size; ++k) c.d = R(dnew, k), c.s[0] = R(o.v, k), nc.push(c);
                }
            }
            for (Opd& o : m.s) reload(o);
            if (dspill) {
                const VReg r = g.regs[d];
                m.d.v = dnew;
                if (r.rc == Rc::kV) spill_access(post, true, R(dnew), static_cast<uint32_t>(slot[d]) * 4u + g.scratch_lane);
                else
                    for (uint8_t k = 0; k < r.size; ++k) lane_op(post, true, dnew, k, static_cast<uint32_t>(lane[d]) + k);
            }
            nc.push(m);
            for (const MInst& p : post) nc.push(p);
        }
        if (nc.failed() || g.regs.failed()) return false;
        g.code = static_cast<Vec<MInst>&&>(nc);
        for (uint32_t k = 0; k < nstart.size(); ++k) g.blk_start[k] = nstart[k];
        return true;
    }

    // Dead defs: instructions without other effects whose register result is not read (interpolated components
    // nobody uses, unread texture results), removed with their now dead sources until none is left
    bool dce() {
        for (bool again = true; again;) {
            again = false;
            if (!liveness()) return false;
            const uint32_t nb = static_cast<uint32_t>(g.blk_start.size());
            Vec<uint8_t> dead;
            Vec<uint32_t> live;
            if (!dead.resize(g.code.size()) || !live.resize(lout.words)) return false;
            for (uint32_t b = 0; b < nb; ++b) {
                for (size_t w = 0; w < lout.words; ++w) live[w] = lout.row(b)[w];
                for (uint32_t i = blk_end(b); i-- > g.blk_start[b];) {
                    const MInst& m = g.code[i];
                    const uint32_t d = def_of(m);
                    const bool pure = m.k == Mk::kValu || m.k == Mk::kCopy || m.k == Mk::kIntrp || m.k == Mk::kSmrd ||
                                      (m.k == Mk::kMimg && !(m.fl & (kFStore | kFAtom))) || m.k == Mk::kReadlane ||
                                      (m.k == Mk::kMubuf && !(m.fl & (kFStore | kFAtom)));
                    // single registers written into groups neither end nor start the group's life here
                    const bool part = d != kNone && g.regs[d].size > 1 && !whole_op(m, m.d);
                    if (pure && d != kNone && !part && g.regs[d].fixed < 0 && !(g.regs[d].flags & kRegWhole) &&
                        !(live[d / 32u] >> (d % 32u) & 1u)) {
                        dead[i] = 1, again = true;
                        continue;
                    }
                    if (d != kNone && !part && !(m.fl & kFDefReads)) bclr(live.data(), d);
                    for_uses(m, [&](uint32_t u) { bset(live.data(), u); });
                }
            }
            if (!again) break;
            Vec<MInst> out;
            Vec<uint32_t> nstart;
            if (!out.reserve(g.code.size()) || !nstart.resize(nb)) return false;
            uint32_t b = 0;
            for (uint32_t i = 0; i <= g.code.size(); ++i) {
                while (b < nb && g.blk_start[b] == i) nstart[b++] = static_cast<uint32_t>(out.size());
                if (i == g.code.size()) break;
                if (!dead[i]) out.push(g.code[i]);
            }
            if (out.failed()) return false;
            g.code = static_cast<Vec<MInst>&&>(out);
            for (uint32_t k = 0; k < nb; ++k) g.blk_start[k] = nstart[k];
        }
        return true;
    }

    // tex_desc + mimg normally serializes every sample behind two waits.
    // On GFX9 issue the descriptor loads before interpolation and coordinate
    // arithmetic. Pair independent samples (e.g. base map + lightmap) so
    // they share the scalar and vector waits. Do this before allocation:
    // the two sets of descriptors and both results must coexist.
    void schedule_samples(const Vec<MInst>& src) {
        auto wait = [](const MInst& m, uint32_t imm) {
            return m.k == Mk::kSopp && m.op == kPWait && m.a == imm;
        };
        auto sample = [&](uint32_t i, uint32_t end) {
            if (end - i < 5) return false;
            const MInst* m = &src[i];
            return m[0].k == Mk::kSmrd && m[0].op == kSmLoad8 && same(m[0].s[0], R(g.r_tab)) && m[0].s[1].k == Opd::kNo &&
                   m[1].k == Mk::kSmrd && m[1].op == kSmLoad4 && same(m[1].s[0], R(g.r_tab)) && m[1].s[1].k == Opd::kNo &&
                   wait(m[2], 0x007f) && m[3].k == Mk::kMimg && m[3].op == 0x20 &&
                   same(m[3].s[1], m[0].d) && same(m[3].s[2], m[1].d) && wait(m[4], 0x0f70);
        };
        // These instructions cannot change the descriptor table pointer or EXEC.
        auto coord = [&](const MInst& m) {
            return (m.k == Mk::kValu || m.k == Mk::kCopy || m.k == Mk::kIntrp) &&
                   m.d.k == Opd::kReg && g.regs[m.d.v].rc == Rc::kV;
        };
        uint32_t out = 0;
        for (uint32_t b = 0; b < g.blk_start.size(); ++b) {
            uint32_t i = g.blk_start[b], end = blk_end(b);
            g.blk_start[b] = out;
            while (i < end) {
                const uint32_t begin = i;
                while (i < end && coord(src[i])) ++i;
                if (!sample(i, end)) {
                    if (i < end) ++i;
                    for (uint32_t k = begin; k < i; ++k) g.code[out++] = src[k];
                    continue;
                }
                const MInst load = src[i], sampler = src[i + 1], image = src[i + 3];
                // isel unpacks a sample with up to four copies. Delay those
                // copies only when the next address neither uses nor redefines them.
                uint32_t unpack = i + 5;
                while (unpack < end && unpack < i + 9 && src[unpack].k == Mk::kCopy &&
                       src[unpack].s[0].k == Opd::kReg && src[unpack].s[0].v == image.d.v &&
                       coord(src[unpack])) ++unpack;
                auto pending = [&](uint32_t v) {
                    if (v == image.d.v) return true;
                    for (uint32_t k = i + 5; k < unpack; ++k)
                        if (v == src[k].d.v) return true;
                    return false;
                };
                uint32_t j = unpack;
                while (j < end && coord(src[j])) {
                    bool dependent = pending(src[j].d.v);
                    for_uses(src[j], [&](uint32_t u) { dependent |= pending(u); });
                    if (dependent) break;
                    ++j;
                }
                const bool pair = sample(j, end) && !pending(src[j + 3].s[0].v);
                g.code[out++] = load;
                g.code[out++] = sampler;
                if (pair) {
                    g.code[out++] = src[j];
                    g.code[out++] = src[j + 1];
                }
                for (uint32_t k = begin; k < i; ++k) g.code[out++] = src[k];
                g.code[out++] = src[i + 2];
                g.code[out++] = image;
                if (pair) {
                    g.regs[image.d.v].flags |= kRegWhole;
                    for (uint32_t k = unpack; k < j; ++k) g.code[out++] = src[k];
                    g.code[out++] = src[j + 3];
                    g.code[out++] = src[j + 4];
                    for (uint32_t k = i + 5; k < unpack; ++k) g.code[out++] = src[k];
                    i = j;
                } else {
                    g.code[out++] = src[i + 4];
                }
                i += 5;
            }
        }
        while (g.code.size() > out) g.code.pop();
    }

    bool run() {
        if (!dce()) return false;
        // spilled classes would carry their copies' short temps to memory too: spilling code allocates uncoalesced
        Vec<MInst> code0;
        Vec<uint32_t> blk0;
        Vec<VReg> regs0;
        if (!code0.copy_from(g.code) || !blk0.copy_from(g.blk_start) || !regs0.copy_from(g.regs)) return false;
        if (g.gen == GcnGen::kGfx9 && g.fs && g.meta.tex_mask) schedule_samples(code0);
        if (!liveness() || !coalesce()) return false;
        for (uint32_t round = 0; round < 8; ++round) {
            if (!liveness()) return false;
            if (scan()) break;
            if (!g.ok) return false;
            if (round == 0 && !code0.empty()) {
                g.code = static_cast<Vec<MInst>&&>(code0), g.regs = static_cast<Vec<VReg>&&>(regs0);
                if (!g.blk_start.copy_from(blk0) || !liveness()) return false;
                if (scan()) break;
            }
            if (!g.ok || !rewrite()) return false;
            if (round == 7) return false;
        }
        v_used = s_used = 0;
        for (uint32_t v = 0; v < g.regs.size(); ++v) {
            if (phys[v] < 0 || start[v] == kNone) continue;
            const uint32_t top = static_cast<uint32_t>(phys[v]) + g.regs[v].size;
            if (g.regs[v].rc == Rc::kV) v_used = top > v_used ? top : v_used;
            else s_used = top > s_used ? top : s_used;
        }
        return true;
    }
};

// --- encoding ---

struct Enc {
    Cg& g;
    Alloc& a;
    GcnShaderProg& p;
    Vec<uint32_t> words; // per instruction: encoded words, branches excluded
    Vec<uint32_t> wfirst, wcount;
    uint32_t pair = 0; // SGPR pair of long jumps
    bool long_used = false;

    uint32_t reg(const Opd& o) const { return static_cast<uint32_t>(a.phys[o.v]) + o.off; }
    // 9-bit source code; *lit receives a literal
    uint32_t src(const Opd& o, uint32_t* lit, bool* has_lit) const {
        switch (o.k) {
            case Opd::kReg: return g.regs[o.v].rc == Rc::kV ? 256u + reg(o) : reg(o);
            case Opd::kHw:  return o.v;
            case Opd::kLit: {
                const uint32_t c = inline_code(o.v);
                if (c != kNone) return c;
                *lit = o.v, *has_lit = true;
                return kLitCode;
            }
            default: return kInl0;
        }
    }
    uint32_t dcode(const Opd& o) const { return o.k == Opd::kReg ? reg(o) : o.v; }

    bool valu(const MInst& m) {
        const VOp op = static_cast<VOp>(m.op);
        const VDesc& v = vdesc(op);
        uint32_t lit = 0;
        bool has_lit = false;
        const uint32_t s0 = src(m.s[0], &lit, &has_lit), s1 = src(m.s[1], &lit, &has_lit),
                       s2 = src(m.s[2], &lit, &has_lit);
        const bool vi = g.vi();
        if (m.fl & kFCompr) {
            if (has_lit) return false;
            uint32_t op3 = 0;
            switch (v.fmt) {
                case kV1: op3 = vi ? 0x140u + v.vi : 0x180u + v.si; break;
                case kV2: op3 = (vi && (v.fl & kViV3)) ? v.vi : 0x100u + (vi ? v.vi : v.si); break;
                case kVC: op3 = vi ? v.vi : v.si; break;
                case kV3: op3 = vi ? v.vi : v.si; break;
            }
            uint8_t abs = 0, neg = 0;
            for (uint8_t i = 0; i < 3; ++i) {
                if (m.s[i].mods & kAbs) abs |= static_cast<uint8_t>(1u << i);
                if (m.s[i].mods & kNeg) neg |= static_cast<uint8_t>(1u << i);
            }
            const uint32_t clamp = (m.fl & kFClamp) ? 1u : 0u;
            const uint32_t d = v.fmt == kVC ? dcode(m.d) : reg(m.d);
            words.push(0xD0000000u | (vi ? (op3 << 16) | (clamp << 15) : (op3 << 17) | (clamp << 11)) |
                       (static_cast<uint32_t>(abs) << 8) | d);
            const bool two = v.fmt == kV1;
            // Binary VOP3 instructions such as v_mul_hi_u32 reserve SRC2.
            // Leave those bits clear instead of encoding an inline zero.
            words.push(s0 | (two ? 0u : s1 << 9) | (m.s[2].k == Opd::kNo ? 0u : s2 << 18) |
                       (static_cast<uint32_t>(neg) << 29));
            return true;
        }
        // Integer arithmetic in the IR only consumes the sum or difference.
        // GFX9 has VOP2 forms which leave VCC untouched.
        const uint32_t opc = g.gen == GcnGen::kGfx9 && (v.fl & kCarry) ? 0x34u + (v.vi - 0x19u)
                                                                      : vi ? v.vi : v.si;
        switch (v.fmt) {
            case kV1: words.push(0x7E000000u | (reg(m.d) << 17) | (opc << 9) | s0); break;
            case kV2: words.push((opc << 25) | (reg(m.d) << 17) | ((s1 - 256u) << 9) | s0); break;
            case kVC: words.push(0x7C000000u | (opc << 17) | ((s1 - 256u) << 9) | s0); break;
            default: return false;
        }
        if (v.fl & kLitK) {
            if (has_lit) return false;
            words.push(m.a);
        } else if (has_lit) {
            words.push(lit);
        }
        return true;
    }

    bool salu(const MInst& m) {
        uint32_t lit = 0;
        bool has_lit = false;
        const uint32_t s0 = src(m.s[0], &lit, &has_lit);
        if (m.k == Mk::kSop1) {
            words.push(0xBE800000u | (dcode(m.d) << 16) | (static_cast<uint32_t>(m.op) << 8) | s0);
        } else {
            uint32_t lit1 = 0;
            bool has1 = false;
            const uint32_t s1 = src(m.s[1], &lit1, &has1);
            if (has_lit && has1 && lit != lit1) return false;
            if (has1) lit = lit1, has_lit = true;
            words.push(0x80000000u | (static_cast<uint32_t>(m.op) << 23) | (dcode(m.d) << 16) | (s1 << 8) | s0);
        }
        if (has_lit) words.push(lit);
        return true;
    }

    // GFX9 extends VM_CNT to six bits. Preserve the no-wait value
    // when waiting only on scalar loads or exports.
    uint32_t wait_imm(uint32_t imm) const {
        return g.gen == GcnGen::kGfx9 && (imm & 15u) == 15u ? imm | 0xc000u : imm;
    }

    bool encode(const MInst& m) {
        switch (m.k) {
            case Mk::kValu: return valu(m);
            case Mk::kSop1:
            case Mk::kSop2: return salu(m);
            case Mk::kCopy: {
                uint32_t lit = 0;
                bool has_lit = false;
                const uint32_t s = src(m.s[0], &lit, &has_lit);
                if (g.regs[m.d.v].rc == Rc::kV) {
                    if (s == 256u + reg(m.d)) return true;
                    words.push(0x7E000000u | (reg(m.d) << 17) | (1u << 9) | s); // v_mov_b32
                } else if (m.s[0].k == Opd::kReg && g.regs[m.s[0].v].rc == Rc::kV) {
                    words.push(0x7E000000u | (reg(m.d) << 17) | (2u << 9) | s); // v_readfirstlane_b32
                } else {
                    if (s == reg(m.d)) return true;
                    words.push(0xBE800000u | (reg(m.d) << 16) | (static_cast<uint32_t>(g.sop(kSMovB32)) << 8) | s);
                }
                if (has_lit) words.push(lit);
                return true;
            }
            case Mk::kSopp: {
                const uint32_t imm = m.op == kPWait ? wait_imm(m.a) : m.a;
                words.push(0xBF800000u | (static_cast<uint32_t>(m.op) << 16) | (imm & 0xFFFFu));
                return true;
            }
            case Mk::kSmrd: {
                const uint32_t d = reg(m.d), base = m.s[0].k == Opd::kReg ? reg(m.s[0]) : m.s[0].v;
                const bool imm = m.s[1].k == Opd::kNo;
                const uint32_t soff = imm ? 0u : reg(m.s[1]);
                if (g.vi()) {
                    words.push(0xC0000000u | (static_cast<uint32_t>(m.op) << 18) | (imm ? 1u << 17 : 0u) | (d << 6) |
                               (base >> 1));
                    words.push(imm ? m.a : soff);
                } else {
                    words.push(0xC0000000u | (static_cast<uint32_t>(m.op) << 22) | (d << 15) | ((base >> 1) << 9) |
                               (imm ? (1u << 8) | (m.a / 4u) : soff));
                }
                return true;
            }
            case Mk::kMubuf: {
                if (m.s[2].k == Opd::kNo) { // buffer_wbinvl1(_vol)
                    words.push(0xE0000000u | (static_cast<uint32_t>(m.op) << 18));
                    words.push(0u);
                    return true;
                }
                const bool st = m.fl & kFStore;
                const uint32_t vdata = st ? reg(m.s[0]) : reg(m.d);
                const uint32_t vaddr = m.s[1].k == Opd::kReg ? reg(m.s[1]) : 0u;
                uint32_t lit = 0;
                bool hl = false;
                const uint32_t soff = m.s[3].k == Opd::kNo ? kInl0 : src(m.s[3], &lit, &hl);
                if (hl || m.a >= 4096u) return false;
                const bool slc = m.fl & kFSlc; // SLC: bit 17 of the first dword on GFX8, bit 22 of the second before
                words.push(0xE0000000u | (static_cast<uint32_t>(m.op) << 18) | ((m.fl & (kFAtom | kFGlc)) ? 1u << 14 : 0u) |
                           ((m.fl & kFIdxen) ? 1u << 13 : 0u) | ((m.fl & kFOffen) ? 1u << 12 : 0u) |
                           (slc && g.vi() ? 1u << 17 : 0u) | m.a);
                words.push(vaddr | (vdata << 8) | ((reg(m.s[2]) >> 2) << 16) | (slc && !g.vi() ? 1u << 22 : 0u) | (soff << 24));
                return true;
            }
            case Mk::kMimg: { // stores: the data in s[3]; atomics return the old value (GLC)
                words.push(0xF0000000u | (static_cast<uint32_t>(m.op) << 18) | ((m.fl & kFDa) ? 1u << 14 : 0u) |
                           ((m.fl & kFAtom) ? 1u << 13 : 0u) | ((m.fl & kFUnorm) ? 1u << 12 : 0u) | ((m.a & 0xFu) << 8));
                const uint32_t ssamp = m.s[2].k == Opd::kReg ? reg(m.s[2]) >> 2 : 0u;
                const uint32_t vdata = (m.fl & kFStore) ? reg(m.s[3]) : reg(m.d);
                words.push(reg(m.s[0]) | (vdata << 8) | ((reg(m.s[1]) >> 2) << 16) | (ssamp << 21));
                return true;
            }
            case Mk::kExp: {
                const uint32_t prefix = g.vi() ? 0xC4000000u : 0xF8000000u;
                words.push(prefix | (m.b & 0xFu) | ((m.a & 0x3Fu) << 4) | ((m.fl & kFCompr) ? 1u << 10 : 0u) |
                           ((m.fl & kFDone) ? 1u << 11 : 0u) | ((m.fl & kFVm) ? 1u << 12 : 0u));
                uint32_t w = 0;
                for (uint8_t i = 0; i < 4; ++i)
                    if (m.s[i].k == Opd::kReg) w |= reg(m.s[i]) << (8 * i);
                words.push(w);
                return true;
            }
            case Mk::kDs: { // ADDR, DATA0, DATA1, VDST
                const uint32_t sh = g.vi() ? 17u : 18u;
                words.push(0xD8000000u | (static_cast<uint32_t>(m.op) << sh) | m.a);
                uint32_t w = reg(m.s[0]);
                for (uint8_t i = 1; i < 3; ++i)
                    if (m.s[i].k == Opd::kReg) w |= reg(m.s[i]) << (8 * i);
                if (m.d.k == Opd::kReg) w |= reg(m.d) << 24;
                words.push(w);
                return true;
            }
            case Mk::kIntrp: {
                const uint32_t prefix = g.vi() ? 0xD4000000u : 0xC8000000u;
                const uint32_t vsrc = m.s[0].k == Opd::kReg ? reg(m.s[0]) : 2u; // P0 for v_interp_mov
                words.push(prefix | (reg(m.d) << 18) | ((static_cast<uint32_t>(m.op) & 3u) << 16) |
                           ((m.a & 0x3Fu) << 10) | ((m.b & 3u) << 8) | vsrc);
                return true;
            }
            case Mk::kReadlane:
            case Mk::kWritelane: {
                const bool rd = m.k == Mk::kReadlane;
                const uint32_t d = reg(m.d), s = rd ? 256u + reg(m.s[0]) : reg(m.s[0]), lanec = 128u + m.a;
                if (g.vi()) {
                    words.push(0xD0000000u | ((rd ? 0x289u : 0x28Au) << 16) | d);
                    words.push(s | (lanec << 9));
                } else {
                    words.push(((rd ? 1u : 2u) << 25) | (d << 17) | (lanec << 9) | s);
                }
                return true;
            }
            case Mk::kBranch:
            case Mk::kLabel:
                return true;
        }
        return false;
    }

    // VALU writing an SGPR, read by memory instructions within 5 wait states (SI-VI hazard)
    static bool valu_sdst(const Cg& g, const MInst& m) {
        if (m.k == Mk::kReadlane) return true;
        if (m.k == Mk::kCopy) return g.regs[m.d.v].rc == Rc::kS && m.s[0].k == Opd::kReg && g.regs[m.s[0].v].rc == Rc::kV;
        return m.k == Mk::kValu && vdesc(static_cast<VOp>(m.op)).fmt == kVC && m.d.k == Opd::kReg;
    }

    bool run() {
        const uint32_t n = static_cast<uint32_t>(g.code.size());
        if (!wfirst.resize(n) || !wcount.resize(n)) return false;
        Vec<uint8_t> nop_after;
        if (!nop_after.resize(n)) return false;
        for (uint32_t i = 0; i < n; ++i) {
            nop_after[i] = 0;
            if (!valu_sdst(g, g.code[i])) continue;
            for (uint32_t j = i + 1, seen = 0; j < n && seen < 5; ++j) {
                const Mk k = g.code[j].k;
                if (k == Mk::kLabel) continue;
                if (k == Mk::kSmrd || k == Mk::kMubuf || k == Mk::kMimg) { nop_after[i] = 1; break; }
                ++seen;
            }
        }
        // exports (and SI buffer stores) read their VGPRs after issue: writes to them wait for expcnt(0) first
        uint64_t exp_busy[4] = {};
        auto busy_range = [&](const Opd& o, bool set) {
            if (o.k != Opd::kReg || g.regs[o.v].rc != Rc::kV) return false;
            const uint32_t first = static_cast<uint32_t>(a.phys[o.v]), last = first + g.regs[o.v].size;
            bool hit = false;
            for (uint32_t r = first; r < last && r < 256u; ++r) {
                hit |= exp_busy[r >> 6] >> (r & 63u) & 1u;
                if (set) exp_busy[r >> 6] |= 1ull << (r & 63u);
            }
            return hit;
        };
        for (uint32_t i = 0; i < n; ++i) {
            wfirst[i] = static_cast<uint32_t>(words.size());
            const MInst& mi = g.code[i];
            const bool any = exp_busy[0] | exp_busy[1] | exp_busy[2] | exp_busy[3];
            if (any && (mi.k == Mk::kLabel || mi.k == Mk::kBranch || (mi.k != Mk::kExp && busy_range(mi.d, false)))) {
                words.push(0xBF8C0000u | wait_imm(0x0F0Fu)); // s_waitcnt expcnt(0)
                exp_busy[0] = exp_busy[1] = exp_busy[2] = exp_busy[3] = 0;
            }
            if (mi.k == Mk::kExp)
                for (uint8_t k = 0; k < 4; ++k) busy_range(mi.s[k], true);
            if (mi.k == Mk::kMubuf && (mi.fl & kFStore) && g.gen == GcnGen::kSi) busy_range(mi.s[0], true);
            if (!encode(g.code[i])) return false;
            if (nop_after[i]) words.push(0xBF800000u | 4u); // s_nop 4
            wcount[i] = static_cast<uint32_t>(words.size()) - wfirst[i];
        }
        if (words.failed()) return false;
        // branch relaxation
        Vec<uint8_t> lng;
        Vec<uint32_t> pos, lpos;
        if (!lng.resize(n) || !pos.resize(n + 1) || !lpos.resize(g.label_blk.size())) return false;
        for (uint8_t& x : lng) x = 0;
        auto bsize = [&](uint32_t i) -> uint32_t {
            if (g.code[i].k != Mk::kBranch) return wcount[i];
            if (!lng[i]) return 1u;
            return g.code[i].op == kPBranch ? 5u : 6u;
        };
        for (bool changed = true; changed;) {
            changed = false;
            uint32_t at = 0;
            for (uint32_t i = 0; i < n; ++i) {
                pos[i] = at;
                if (g.code[i].k == Mk::kLabel) lpos[g.code[i].a] = at;
                at += bsize(i);
            }
            pos[n] = at;
            for (uint32_t i = 0; i < n; ++i) {
                if (g.code[i].k != Mk::kBranch || lng[i]) continue;
                const int64_t rel = static_cast<int64_t>(lpos[g.code[i].a]) - pos[i] - 1;
                if (rel < -32768 || rel > 32767) lng[i] = 1, changed = true, long_used = true;
            }
        }
        for (uint32_t i = 0; i < n; ++i) {
            const MInst& m = g.code[i];
            if (m.k != Mk::kBranch) {
                for (uint32_t k = 0; k < wcount[i]; ++k) p.emit(words[wfirst[i] + k]);
                continue;
            }
            const uint32_t target = lpos[m.a];
            if (!lng[i]) {
                const int32_t rel = static_cast<int32_t>(target) - static_cast<int32_t>(pos[i]) - 1;
                p.emit(0xBF800000u | (static_cast<uint32_t>(m.op) << 16) | static_cast<uint16_t>(rel));
                continue;
            }
            uint32_t at = pos[i];
            if (m.op != kPBranch) { // inverted condition skips the long jump
                const uint16_t inv = m.op == kPExecz ? kPExecnz : kPExecz;
                p.emit(0xBF800000u | (static_cast<uint32_t>(inv) << 16) | 5u);
                ++at;
            }
            // s_getpc_b64 gives the address after itself
            const int64_t off = (static_cast<int64_t>(target) - (at + 1)) * 4;
            p.emit(0xBE800000u | (pair << 16) | (static_cast<uint32_t>(g.sop(kSGetpc)) << 8));
            p.emit(0x80000000u | (static_cast<uint32_t>(g.sop(kSAddU32)) << 23) | (pair << 16) | (kLitCode << 8) | pair);
            p.emit(static_cast<uint32_t>(off));
            p.emit(0x80000000u | (static_cast<uint32_t>(g.sop(kSAddcU32)) << 23) | ((pair + 1) << 16) |
                   ((off < 0 ? 193u : kInl0) << 8) | (pair + 1));
            p.emit(0xBE800000u | (static_cast<uint32_t>(g.sop(kSSetpc)) << 8) | pair);
        }
        return !p.overflow;
    }
};

} // namespace

bool cg_zero_entry_temps(Cg& g) {
    Alloc pre(g);
    if (!pre.liveness()) return false;
    Vec<MInst> zero;
    for (uint32_t v = 0; v < g.regs.size() && v / 32u < pre.entry.size(); ++v) {
        if (!(pre.entry[v / 32u] >> (v % 32u) & 1u) || g.regs[v].fixed >= 0 || (g.regs[v].flags & kRegWhole)) continue;
        for (uint8_t k = 0; k < g.regs[v].size; ++k) {
            MInst m;
            m.k = Mk::kCopy, m.d = R(v, k), m.s[0] = L(0);
            if (!zero.push(m)) return false;
        }
    }
    return insert_at(g, g.prologue_end, zero);
}

bool cg_ra_and_encode(Cg& g, GcnGen gen, const S::Module& ir, const GcnCgOpts& opts,
                      uint32_t hw_sgprs, uint32_t hw_vgprs, GcnShaderProg& out_prog, GcnPipeShader& out_meta) {
    // Addressable SGPRs (Mesa ac_gpu_info / ACO get_addr_regs_from_waves): 104 on GFX6-7, 102 on GFX8-9, 94 with
    // the Tonga/Iceland SGPR init bug; two stay free for long jumps
    const uint32_t s_addr = opts.sgpr_init_bug ? 94u : gen >= GcnGen::kVi ? 102u : 104u;
    Alloc a(g);
    a.s_limit = s_addr - 2u;
    // all waves of a workgroup share one CU: 256 VGPRs per SIMD for the waves each of the 4 SIMDs takes
    if (g.cs) {
        const uint32_t waves = (ir.local_size[0] * ir.local_size[1] * ir.local_size[2] + 63u) / 64u;
        a.v_limit = (256u / ((waves + 3u) / 4u)) & ~3u;
    }
    if (!a.run() || !g.ok) return false;
    out_meta.scratch_lane_bytes = g.scratch_lane + a.nslots * 4u;
    Enc e{g, a, out_prog, {}, {}, {}, 0, false};
    e.pair = (a.s_used + 1u) & ~1u;
    if (e.pair < hw_sgprs) e.pair = hw_sgprs;
    if (!e.run()) return false;

    uint32_t vg = a.v_used > hw_vgprs ? a.v_used : hw_vgprs;
    uint32_t sg = a.s_used > hw_sgprs ? a.s_used : hw_sgprs;
    if (e.long_used) sg = e.pair + 2u;
    // VCC counts (ACO get_extra_sgprs); allocation granules of 8 (GFX6-7) and 16 (GFX8-9) SGPRs, 4 VGPRs
    const uint32_t gran = gen >= GcnGen::kVi ? 16u : 8u;
    sg = ((sg + 2u + gran - 1u) / gran) * gran;
    if (opts.sgpr_init_bug) sg = 96u;
    out_meta.num_sgprs = sg;
    out_meta.num_vgprs = (vg + 3u) & ~3u;
    // LDS per workgroup (Mesa lds_size_per_workgroup)
    return !g.cs || out_meta.lds_bytes <= (gen == GcnGen::kSi ? 32768u : 65536u);
}

} // namespace fb::gcn::cg
