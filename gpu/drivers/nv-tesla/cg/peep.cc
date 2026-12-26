// G80 LIR peephole passes between instruction selection and register allocation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-tesla/cg/lir.h"

namespace fb::nvt::cg {
namespace {

using g80::hi;
using g80::lo;

bool is_set(Insn b) { // iset / fset with a register result, no immediate, no $c write
    const uint32_t l = lo(b), h = hi(b);
    return ((l & 0xf0000003u) == 0x30000001u || (l & 0xf0000003u) == 0xb0000001u) && (h & 0xe0000000u) == 0x60000000u &&
           (h & 3) == 0 && !(h & 0x40) && !g80::predicated(b);
}

// $c<c> = (r != 0) as emitted for branch, kill and select conditions
int ne0_test(Insn b) {
    for (uint8_t c = 0; c < 4; ++c)
        if (b == g80::cwrite(g80::discard_dst(g80::iset(0, g80::kNe, 0, g80::R(g80::kRZ), false)), c)) return c;
    return -1;
}

// Long ALU forms that may write o[] instead of a register (Mesa nv50 setDst with FILE_SHADER_OUTPUT)
bool out_capable(Insn b) {
    const uint32_t l = lo(b), h = hi(b);
    if ((l & 3) != 1 || (h & 3) != 0 || (h & 0x48) || g80::predicated(b)) return false;
    switch (l >> 28) {
    case 0x1: return b == g80::mov(0, 0) || b == g80::mov(0, g80::kRZ) || (b & ~(Insn{0x7f} << 9)) == g80::ld_a(0, 0);
    case 0x2: case 0x3: case 0xa: case 0xe: return true;
    case 0xb: return (h & 0xe0000000u) != 0xc0000000u; // not preop
    case 0xc: return !(h & 0x80000000u);               // not quadop
    case 0xd: return (h & 0xe0000000u) == 0;            // logic
    default: return false;
    }
}

// Long forms whose only effect is the register result: moves, loads, interpolation and ALU ops
bool pure(Insn b) {
    const uint32_t l = lo(b), h = hi(b);
    if ((l & 3) != 1 || (h & 3) == 1 || (h & 3) == 2 || (h & 0x48)) return false;
    switch (l >> 28) {
    case 0x1: case 0x2: case 0x3: case 0x6: case 0x8: case 0x9: case 0xa: case 0xb: case 0xc: case 0xe: return true;
    case 0xd: return (h & 0xe0000000u) == 0 || (h & 0xe0000000u) == 0x40000000u; // logic, ld l[]
    default: return false;
    }
}

// o[] word of "st b32 o[word] $r" (the value in the C slot), or -1
int st_o_word(const LInst& in) {
    if (in.kind != Kind::kNormal || (in.bits & ~(Insn{0x3fff} << 9)) != g80::st_o(0, 0)) return -1;
    return static_cast<int>((lo(in.bits) >> 9) & 0x3fff);
}

// Rewrites pairs (x = code[i - 1], y = code[i]) in one block where x writes the register y reads in the slots of
// ys_mask (and no other) and that register is dead after y: apply(x, y) folds y into x
template <class Match, class Apply> const char* fuse_pairs(Lir& L, unsigned ys_mask, Match match, Apply apply) {
    const unsigned ys = static_cast<unsigned>(__builtin_ctz(ys_mask));
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    Vec<uint32_t> live;
    Vec<uint8_t> fuse;
    if (!live.resize(lv.words) || !fuse.resize(L.code.size())) return "out of memory";
    for (uint8_t& f : fuse) f = 0;
    bool any = false;
    for (size_t b = 0; b < lv.nb; ++b) {
        for (size_t w = 0; w < lv.words; ++w) live[w] = lv.lout[b * lv.words + w];
        for (uint32_t i = lv.bstart[b + 1]; i-- > lv.bstart[b];) {
            const LInst& y = L.code[i];
            if (i > lv.bstart[b] && y.kind == Kind::kNormal) {
                const LInst& x = L.code[i - 1];
                const Ref d = x.slot[0], r = y.slot[ys];
                if (x.kind == Kind::kNormal && x.defs == 1 && !x.partial && d.v != kNoV && d.v == r.v && !d.sub && !d.half &&
                    !r.sub && !r.half && !((live[d.v / 32] >> (d.v % 32)) & 1) && L.vregs[d.v].fixed < 0 && match(x, y)) {
                    bool other = false; // y reads the register only in that slot
                    for (unsigned k = 0; k < kSlots; ++k)
                        other |= ((ys_mask >> k) & 1) ? y.slot[k].v != r.v || y.slot[k].sub || y.slot[k].half
                                                      : y.slot[k].v == d.v;
                    if (!other) fuse[i] = 1, any = true;
                }
            }
            for_defs(y, [&](uint32_t v) {
                if (!y.partial && !y.predicated()) live[v / 32] &= ~(1u << (v % 32));
            });
            for_uses(L, y, [&](uint32_t v) { live[v / 32] |= 1u << (v % 32); });
        }
    }
    if (!any) return nullptr;
    size_t w = 0;
    for (size_t i = 0; i < L.code.size(); ++i) {
        if (fuse[i]) {
            LInst& x = L.code[w - 1];
            apply(x, L.code[i]);
            continue;
        }
        L.code[w++] = L.code[i];
    }
    return L.code.resize(w) ? nullptr : "out of memory";
}

// Register load of a constant: long immediate move or c[] word without address register into one scalar vreg
bool const_load(const Lir& L, const LInst& in) {
    if (in.kind != Kind::kNormal || in.defs != 1 || in.partial || in.slot[0].v == kNoV || in.slot[0].sub || in.slot[0].half ||
        L.vregs[in.slot[0].v].fixed >= 0 || L.vregs[in.slot[0].v].size != 1 || in.imp_n)
        return false;
    for (unsigned k = 1; k < kSlots; ++k)
        if (in.slot[k].v != kNoV) return false;
    const uint32_t l = g80::lo(in.bits), h = g80::hi(in.bits);
    const bool imm = (l & ~(0x3fu << 16)) == 0x10008001u && (h & 3) == 3 && !(h >> 28);
    const bool cb = !in.predicated() && (l & 0xfc0001ffu) == 0x10000001u && (h & ~(0xfu << 22)) == 0x2400c780u;
    return imm || cb;
}
// Defs per vreg, saturating at 2
bool def_counts(const Lir& L, Vec<uint8_t>& ndef) {
    if (!ndef.resize(L.vregs.size())) return false;
    for (uint8_t& d : ndef) d = 0;
    for (const LInst& in : L.code) for_defs(in, [&](uint32_t v) { ndef[v] += ndef[v] < 2; });
    return true;
}
// Replaces vreg uses through map
void rename(Lir& L, const Vec<uint32_t>& map) {
    for (LInst& in : L.code)
        for (unsigned k = 0; k < kSlots; ++k)
            if (in.slot[k].v != kNoV) in.slot[k].v = map[in.slot[k].v];
    for (uint32_t& v : L.imp) v = map[v];
}

} // namespace

// "st b32 l[off] $r" without predicate or address register: off, else -1
int64_t st_l_off(const LInst& in) {
    if (in.kind != Kind::kNormal || (in.bits & ~(Insn{0xffff} << 9)) != g80::st_l(0, 0)) return -1;
    return (lo(in.bits) >> 9) & 0xffff;
}
// "ld b32 $r l[off]" without predicate or address register: off, else -1
int64_t ld_l_off(const LInst& in) {
    if (in.kind != Kind::kNormal || (in.bits & ~(Insn{0xffff} << 9)) != g80::ld_l(0, 0)) return -1;
    return (lo(in.bits) >> 9) & 0xffff;
}
// Any l[] access: its byte range [a, b), the whole space for addressed ones; false for others
bool l_range(const LInst& in, uint32_t& a, uint32_t& b) {
    const uint32_t l = lo(in.bits), h = hi(in.bits);
    if (in.kind != Kind::kNormal || (l & 0xf0000003u) != 0xd0000001u || ((h >> 29) != 2 && (h >> 29) != 3)) return false;
    const uint32_t sz = (h >> 21) & 7, n = sz == 5 ? 16 : sz == 4 ? 8 : 4;
    if ((l & 0x0c000000u) || (h & 4)) a = 0, b = ~0u; // $a relative
    else a = (l >> 9) & 0xffff, b = a + n;
    return true;
}

// Definitions dead after their instruction go, repeated for the inputs of the removed ones (zero initialized
// temps overwritten before any read, unused results)
// "mov $s $r63; ...; [(cc $c)] mov $d $s" in one block with no write of $s in between: the copy reads $r63, and the
// first move goes once nothing else reads $s (a temp named after the block's zero copied into results)
const char* zero_copies(Lir& L) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    Vec<uint32_t> zero_blk; // 1 + block in which the vreg holds zero
    if (!zero_blk.resize(L.vregs.size())) return "out of memory";
    for (uint32_t& z : zero_blk) z = 0;
    for (size_t b = 0; b < lv.nb; ++b)
        for (uint32_t i = lv.bstart[b]; i < lv.bstart[b + 1]; ++i) {
            LInst& in = L.code[i];
            const uint32_t blk = static_cast<uint32_t>(b + 1);
            if (in.kind == Kind::kNormal && g80::with_pred(in.bits, g80::Pred{}) == g80::mov(0, 0) && in.slot[1].v != kNoV &&
                !in.slot[1].sub && !in.slot[1].half && zero_blk[in.slot[1].v] == blk) {
                in.bits |= Insn{g80::kRZ} << g80::kPosA;
                in.slot[1] = Ref{};
            }
            for_defs(in, [&](uint32_t v) { zero_blk[v] = 0; });
            if (in.kind == Kind::kNormal && in.bits == g80::mov(0, g80::kRZ) && in.defs == 1 && !in.partial &&
                in.slot[0].v != kNoV && !in.slot[0].sub && !in.slot[0].half && L.vregs[in.slot[0].v].size == 1)
                zero_blk[in.slot[0].v] = blk;
        }
    return nullptr;
}

// "mov $d $s; ...; [(p)] mov $d $s" in one block with neither register written in between: the second move goes
// (results set to a default and set again in an if-converted arm)
const char* same_moves(Lir& L) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    Vec<uint8_t> drop;
    if (!drop.resize(L.code.size())) return "out of memory";
    for (uint8_t& d : drop) d = 0;
    bool any = false;
    const Insn pm = Insn{0x7f} << 39;
    auto is_mov = [&](const LInst& in) {
        const Insn b = in.bits & ~pm;
        return in.kind == Kind::kNormal && in.defs == 1 && !in.slot[0].sub && !in.slot[0].half && !in.slot[1].sub &&
               !in.slot[1].half && in.slot[0].v != kNoV &&
               ((b == (g80::mov(0, 0) & ~pm) && in.slot[1].v != kNoV) || (b == (g80::mov(0, g80::kRZ) & ~pm) && in.slot[1].v == kNoV));
    };
    for (size_t b = 0; b < lv.nb; ++b)
        for (uint32_t i = lv.bstart[b]; i < lv.bstart[b + 1]; ++i) {
            const LInst& y = L.code[i];
            if (!is_mov(y) || y.partial) continue;
            for (uint32_t j = i; j-- > lv.bstart[b];) {
                const LInst& x = L.code[j];
                if (drop[j]) continue;
                bool defs = false;
                for_defs(x, [&](uint32_t v) { defs |= v == y.slot[0].v || v == y.slot[1].v; });
                if (!defs) continue;
                if (is_mov(x) && !x.predicated() && !x.partial && x.slot[0].v == y.slot[0].v && x.slot[1].v == y.slot[1].v &&
                    (x.bits & ~pm) == (y.bits & ~pm))
                    drop[i] = 1, any = true;
                break;
            }
        }
    if (!any) return nullptr;
    size_t w = 0;
    for (size_t i = 0; i < L.code.size(); ++i)
        if (!drop[i]) L.code[w++] = L.code[i];
    return L.code.resize(w) ? nullptr : "out of memory";
}

const char* drop_dead(Lir& L) {
    Vec<uint32_t> live;
    Vec<uint8_t> dead;
    for (bool any = true; any;) {
        any = false;
        Live lv;
        if (const char* e = liveness(L, lv)) return e;
        if (!live.resize(lv.words) || !dead.resize(L.code.size())) return "out of memory";
        for (size_t b = 0; b < lv.nb; ++b) {
            for (size_t w = 0; w < lv.words; ++w) live[w] = lv.lout[b * lv.words + w];
            for (uint32_t i = lv.bstart[b + 1]; i-- > lv.bstart[b];) {
                const LInst& in = L.code[i];
                const uint32_t d = in.slot[0].v;
                dead[i] = in.kind == Kind::kNormal && in.defs == 1 && d != kNoV && L.vregs[d].fixed < 0 &&
                          !((live[d / 32] >> (d % 32)) & 1) && pure(in.bits);
                if (dead[i]) {
                    any = true;
                    continue;
                }
                for_defs(in, [&](uint32_t v) {
                    if (!in.partial && !in.predicated()) live[v / 32] &= ~(1u << (v % 32));
                });
                for_uses(L, in, [&](uint32_t v) { live[v / 32] |= 1u << (v % 32); });
            }
        }
        if (!any) break;
        size_t w = 0;
        for (size_t i = 0; i < L.code.size(); ++i)
            if (!dead[i]) L.code[w++] = L.code[i];
        if (!L.code.resize(w)) return "out of memory";
    }
    return nullptr;
}

// Stores of 4 (2) words to l[16k] (l[8k]) in one block become one b128 (b64) store of a register tuple at the last
// of them (Mesa nv50 MemoryOpt combineSt): values with one def and one use are computed into the tuple, others copied
const char* vector_stores(Lir& L) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    const size_t nv = L.vregs.size(), n = L.code.size();
    Vec<uint32_t> ndef, nuse, defat;
    if (!ndef.resize(nv) || !nuse.resize(nv) || !defat.resize(nv)) return "out of memory";
    for (size_t v = 0; v < nv; ++v) ndef[v] = nuse[v] = 0;
    for (size_t i = 0; i < n; ++i) {
        const LInst& in = L.code[i];
        for_defs(in, [&](uint32_t v) { ++ndef[v], defat[v] = static_cast<uint32_t>(i); });
        for (unsigned k = 0; k < kSlots; ++k)
            if (in.slot[k].v != kNoV && !((in.defs >> k) & 1)) ++nuse[in.slot[k].v];
        for (uint32_t k = 0; k < in.imp_n; ++k) ++nuse[L.imp[in.imp_off + k]];
    }
    struct Group {
        uint32_t member[4], base;
        uint8_t words, into; // into: bit per member whose value def writes the tuple
    };
    Vec<uint8_t> act; // 0 kept, 1 merged away, 2 the last member: the group's store goes here
    Vec<uint32_t> gidx;
    Vec<Group> grp;
    if (!act.resize(n) || !gidx.resize(n)) return "out of memory";
    for (uint8_t& a : act) a = 0;
    for (size_t b = 0; b < lv.nb; ++b) {
        const uint32_t end = lv.bstart[b + 1];
        for (uint32_t i = lv.bstart[b]; i < end; ++i) {
            const int64_t off = st_l_off(L.code[i]);
            if (off < 0 || act[i]) continue;
            for (uint8_t words = 4; words >= 2; words = static_cast<uint8_t>(words / 2)) {
                const uint32_t base = static_cast<uint32_t>(off) & ~(4u * words - 1);
                uint32_t mem[4] = {}, last = i;
                uint8_t have = 0;
                for (uint32_t j = i; j < end && have != (1u << words) - 1; ++j) {
                    uint32_t a0, a1;
                    if (!l_range(L.code[j], a0, a1) || a1 <= base || a0 >= base + 4 * words) continue;
                    const int64_t o = st_l_off(L.code[j]);
                    if (o < 0 || act[j]) break;
                    const uint32_t w = static_cast<uint32_t>(o - base) / 4;
                    const Ref r = L.code[j].slot[0];
                    if (((have >> w) & 1) || r.v == kNoV || L.vregs[r.v].size != 1 || r.sub || r.half) break;
                    mem[w] = j, last = j, have |= static_cast<uint8_t>(1u << w);
                }
                if (have != (1u << words) - 1) continue;
                uint8_t into = 0, copies = 0;
                bool ok = true;
                for (uint8_t k = 0; k < words && ok; ++k) {
                    const uint32_t v = L.code[mem[k]].slot[0].v, d = defat[v];
                    const LInst& x = L.code[d];
                    if (ndef[v] == 1 && nuse[v] == 1 && d >= lv.bstart[b] && d < mem[k] && x.kind == Kind::kNormal && x.defs == 1 &&
                        x.slot[0].v == v && !x.partial && !x.predicated() && L.vregs[v].fixed < 0) {
                        into |= static_cast<uint8_t>(1u << k);
                        continue;
                    }
                    ++copies; // the copy at the last member reads the value: no redefinition up to there
                    for (uint32_t j = mem[k] + 1; j < last && ok; ++j) for_defs(L.code[j], [&](uint32_t u) { ok &= u != v; });
                }
                if (!ok || copies + 1 >= words) continue;
                Group g{{}, base, words, into};
                for (uint8_t k = 0; k < words; ++k) g.member[k] = mem[k], act[mem[k]] = 1;
                act[last] = 2, gidx[last] = static_cast<uint32_t>(grp.size());
                if (!grp.push(g)) return "out of memory";
                break;
            }
        }
    }
    if (grp.empty()) return nullptr;
    const uint32_t first_tuple = static_cast<uint32_t>(L.vregs.size());
    Vec<uint32_t> tuple;
    if (!tuple.resize(grp.size())) return "out of memory";
    for (size_t gi = 0; gi < grp.size(); ++gi) {
        const Group& g = grp[gi];
        tuple[gi] = L.vreg(g.words);
        for (uint8_t k = 0; k < g.words; ++k)
            if ((g.into >> k) & 1) {
                LInst& x = L.code[defat[L.code[g.member[k]].slot[0].v]];
                x.slot[0] = Ref{tuple[gi], k, 0}, x.partial = true;
            }
    }
    Vec<LInst> out;
    for (size_t i = 0; i < n; ++i) {
        if (act[i] == 1) continue;
        if (act[i] == 0) {
            if (!out.push(L.code[i])) return "out of memory";
            continue;
        }
        const Group& g = grp[gidx[i]];
        const uint32_t t = tuple[gidx[i]];
        for (uint8_t k = 0; k < g.words; ++k) {
            if ((g.into >> k) & 1) continue;
            LInst mv;
            mv.bits = g80::mov(0, 0), mv.defs = 1, mv.partial = true;
            mv.slot[0] = Ref{t, k, 0}, mv.slot[1] = L.code[g.member[k]].slot[0];
            if (!out.push(mv)) return "out of memory";
        }
        LInst st = L.code[i];
        st.bits = (g80::st_l(g.base, 0) & ~(Insn{7} << 53)) | Insn{g.words == 4 ? 5u : 4u} << 53; // b128 / b64
        st.slot[0] = Ref{t, 0, 0};
        if (!out.push(st)) return "out of memory";
    }
    // The first write of each tuple starts its value
    Vec<uint8_t> started;
    if (!started.resize(L.vregs.size() - first_tuple) || L.vregs.failed()) return "out of memory";
    for (uint8_t& x : started) x = 0;
    for (LInst& in : out)
        if ((in.defs & 1) && in.slot[0].v != kNoV && in.slot[0].v >= first_tuple && !started[in.slot[0].v - first_tuple])
            started[in.slot[0].v - first_tuple] = 1, in.partial = false;
    L.code = static_cast<Vec<LInst>&&>(out);
    return nullptr;
}

// Loads of 4 (2) words from l[16k] (l[8k]) in one block become one b128 (b64) load into a register tuple at the first
// of them, the values read as its components (Mesa nv50 MemoryOpt::combineLd)
const char* vector_loads(Lir& L) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    const size_t nv = L.vregs.size(), n = L.code.size();
    Vec<uint32_t> ndef;
    Vec<uint8_t> pinned; // implicit uses name whole vregs
    if (!ndef.resize(nv) || !pinned.resize(nv)) return "out of memory";
    for (size_t v = 0; v < nv; ++v) ndef[v] = 0, pinned[v] = 0;
    for (const LInst& in : L.code) for_defs(in, [&](uint32_t v) { ++ndef[v]; });
    for (const uint32_t v : L.imp) pinned[v] = 1;
    Vec<uint8_t> act; // 0 kept, 1 merged away, 2 the first member: the group's load goes here
    Vec<Ref> ren;     // per vreg: its tuple component, v kNoV if none
    struct Group {
        uint32_t base, tuple;
        uint8_t words;
    };
    Vec<Group> grp;
    Vec<uint32_t> gidx;
    if (!act.resize(n) || !gidx.resize(n) || !ren.resize(nv)) return "out of memory";
    for (uint8_t& a : act) a = 0;
    for (Ref& r : ren) r = Ref{};
    auto loadable = [&](const LInst& in) {
        const Ref r = in.slot[0];
        return r.v != kNoV && !r.sub && !r.half && L.vregs[r.v].size == 1 && L.vregs[r.v].fixed < 0 && ndef[r.v] == 1 &&
               !pinned[r.v];
    };
    for (size_t b = 0; b < lv.nb; ++b) {
        const uint32_t end = lv.bstart[b + 1];
        for (uint32_t i = lv.bstart[b]; i < end; ++i) {
            const int64_t off = ld_l_off(L.code[i]);
            if (off < 0 || act[i] || !loadable(L.code[i])) continue;
            for (uint8_t words = 4; words >= 2; words = static_cast<uint8_t>(words / 2)) {
                const uint32_t base = static_cast<uint32_t>(off) & ~(4u * words - 1);
                uint32_t mem[4] = {};
                uint8_t have = 0;
                // members while nothing writes the group's bytes (other loads of them may stay)
                for (uint32_t j = i; j < end && have != (1u << words) - 1; ++j) {
                    uint32_t a0, a1;
                    if (!l_range(L.code[j], a0, a1) || a1 <= base || a0 >= base + 4 * words) continue;
                    const int64_t o = ld_l_off(L.code[j]);
                    if (o < 0) {
                        if ((hi(L.code[j].bits) >> 29) == 3) break; // a store
                        continue;
                    }
                    const uint32_t w = static_cast<uint32_t>(o - base) / 4;
                    if (act[j] || ((have >> w) & 1) || !loadable(L.code[j])) continue;
                    mem[w] = j, have |= static_cast<uint8_t>(1u << w);
                }
                if (have != (1u << words) - 1) continue;
                const uint32_t t = L.vreg(words);
                for (uint8_t k = 0; k < words; ++k) act[mem[k]] = 1, ren[L.code[mem[k]].slot[0].v] = Ref{t, k, 0};
                act[i] = 2, gidx[i] = static_cast<uint32_t>(grp.size());
                if (!grp.push(Group{base, t, words}) || L.vregs.failed()) return "out of memory";
                break;
            }
        }
    }
    if (grp.empty()) return nullptr;
    size_t w = 0;
    for (size_t i = 0; i < n; ++i) {
        if (act[i] == 1) continue;
        LInst in = L.code[i];
        if (act[i] == 2) {
            const Group& g = grp[gidx[i]];
            in.bits = (g80::ld_l(0, g.base) & ~(Insn{7} << 53)) | Insn{g.words == 4 ? 5u : 4u} << 53; // b128 / b64
            in.slot[0] = Ref{g.tuple, 0, 0};
        } else {
            for (Ref& r : in.slot)
                if (r.v != kNoV && r.v < nv && ren[r.v].v != kNoV) r = Ref{ren[r.v].v, static_cast<uint8_t>(ren[r.v].sub + r.sub), r.half};
        }
        L.code[w++] = in;
    }
    return L.code.resize(w) ? nullptr : "out of memory";
}

// Predicable: long forms with a predicate field and no $c write; no interpolation or quadop (they read other
// lanes), texture or flow (Mesa TargetNV50::mayPredicate)
bool predicable(const LInst& in) {
    const uint32_t l = lo(in.bits), h = hi(in.bits);
    if (in.kind != Kind::kNormal || (l & 3) != 1 || (h & 3) != 0 || (h & 0x40) || in.predicated()) return false;
    switch (l >> 28) {
    case 0x0: return (h & 0xffc00000u) == 0x80c00000u; // st o[]
    case 0x1: case 0x2: case 0x3: case 0x6: case 0x9: case 0xa: case 0xb: case 0xe: return true;
    case 0xc: return !(h & 0x80000000u); // not quadop
    case 0xd: return (h >> 29) == 0 || (h >> 29) == 2 || (h >> 29) == 3; // logic, ld / st l[]
    default: return false;
    }
}

// Small IF / ELSE arms become instructions predicated on the branch condition (Mesa
// FlatteningPass::tryPredicateConditional): "[joinat E] ($c) bra L; then; [bra E;] L: else; E: [join]". Pure
// instructions whose results live only within their arm stay unpredicated (also the immediate forms, which have
// no predicate field): only that arm's lanes use them. Not inside quadon regions or at quad keep-alive labels.
const char* if_convert(Lir& L) {
    const size_t n = L.code.size(), nv = L.vregs.size();
    Vec<uint32_t> refs, label_at, first, last;
    Vec<uint8_t> drop;
    if (!refs.resize(L.labels) || !label_at.resize(L.labels) || !first.resize(nv) || !last.resize(nv) || !drop.resize(n))
        return "out of memory";
    for (uint32_t& r : refs) r = 0;
    for (uint8_t& d : drop) d = 0;
    for (size_t v = 0; v < nv; ++v) first[v] = ~0u, last[v] = 0;
    for (size_t i = 0; i < n; ++i) {
        const LInst& in = L.code[i];
        if (in.kind == Kind::kLabel) label_at[in.target] = static_cast<uint32_t>(i);
        else if (in.kind == Kind::kBra || in.kind == Kind::kJoinAt || in.kind == Kind::kPreBrk || in.kind == Kind::kBrk)
            ++refs[in.target];
        auto see = [&](uint32_t v) {
            if (first[v] == ~0u) first[v] = static_cast<uint32_t>(i);
            last[v] = static_cast<uint32_t>(i);
        };
        for (unsigned s = 0; s < kSlots; ++s)
            if (in.slot[s].v != kNoV) see(in.slot[s].v);
        for (uint32_t k = 0; k < in.imp_n; ++k) see(L.imp[in.imp_off + k]);
    }
    for (const uint32_t v : L.imp) first[v] = 0, last[v] = static_cast<uint32_t>(n); // fixed uses: never local
    for (size_t v = 0; v < nv; ++v)
        if (L.vregs[v].fixed >= 0) first[v] = 0, last[v] = static_cast<uint32_t>(n);
    // instructions of an arm [a, b): 1 predicate it, 2 leave it (results local to the arm); count or -1
    Vec<uint8_t> how, split;
    Vec<Insn> spred;
    if (!how.resize(n) || !split.resize(n) || !spred.resize(n)) return "out of memory";
    for (uint8_t& x : split) x = 0;
    // seen: per vreg the IF (its branch index + 1) that last named it; live_in: live into that IF
    Vec<uint32_t> seen;
    if (!seen.resize(nv)) return "out of memory";
    for (uint32_t& x : seen) x = 0;
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    const uint32_t* live_in = nullptr;
    uint32_t region = 0;
    auto arm = [&](size_t a, size_t b) {
        int cnt = 0;
        for (size_t k = a; k < b; ++k) {
            const LInst& in = L.code[k];
            if (in.kind != Kind::kNormal) return -1;
            // results local to the arm, or the first write in the IF of a value not live into it
            bool local = in.defs != 0 && !in.partial && pure(in.bits) && !in.predicated();
            for (unsigned s = 0; s < kSlots && local; ++s)
                if ((in.defs >> s) & 1) {
                    const uint32_t v = in.slot[s].v;
                    bool reads = false;
                    for (unsigned u = 0; u < kSlots; ++u) reads |= !((in.defs >> u) & 1) && in.slot[u].v == v;
                    local = (first[v] == k && last[v] < b) ||
                            (seen[v] != region && !((live_in[v / 32] >> (v % 32)) & 1) && !reads && L.vregs[v].fixed < 0);
                }
            for (unsigned s = 0; s < kSlots; ++s)
                if (in.slot[s].v != kNoV) seen[in.slot[s].v] = region;
            const bool mov_imm = (lo(in.bits) >> 28) == 1 && (lo(in.bits) & 3) == 1 && (hi(in.bits) & 3) == 3 && in.defs == 1 &&
                                 !in.partial && in.slot[0].v != kNoV && !in.slot[0].sub && !in.slot[0].half &&
                                 L.vregs[in.slot[0].v].size == 1 && in.slot[1].v == kNoV;
            if (local) how[k] = 2;
            else if (predicable(in)) how[k] = 1;
            else if (mov_imm) how[k] = 3, ++cnt; // immediate into a fresh register, then a predicated copy
            else return -1;
            ++cnt;
        }
        return cnt;
    };
    // the condition depends on immediates and constants only: one path for all lanes, so only short arms pay off
    auto uniform = [&](size_t br, uint8_t c) {
        size_t w = br;
        while (w-- > 0 && L.code[w].kind == Kind::kNormal && !((hi(L.code[w].bits) & 0x40) && ((hi(L.code[w].bits) >> 4) & 3) == c)) {}
        if (w >= br || L.code[w].kind != Kind::kNormal) return false;
        for (unsigned s = 0; s < kSlots; ++s) {
            const uint32_t u = L.code[w].slot[s].v;
            if (u == kNoV || ((L.code[w].defs >> s) & 1)) continue;
            size_t d = w;
            bool found = false;
            while (!found && d-- > 0 && L.code[d].kind == Kind::kNormal) for_defs(L.code[d], [&](uint32_t x) { found |= x == u; });
            if (!found) return false;
            for (unsigned t = 0; t < kSlots; ++t)
                if (L.code[d].slot[t].v != kNoV && !((L.code[d].defs >> t) & 1)) return false;
        }
        return true;
    };
    auto run = [&](size_t at, uint32_t& nref, bool& kept) {
        nref = 0, kept = false;
        for (; at < n && L.code[at].kind == Kind::kLabel; ++at) nref += refs[L.code[at].target], kept |= L.code[at].imp_n != 0;
        return at;
    };
    auto in_run = [&](size_t at, uint32_t t) {
        for (; at < n && L.code[at].kind == Kind::kLabel; ++at)
            if (L.code[at].target == t) return true;
        return false;
    };
    const Insn kQuadOn = g80::flow(g80::kQuadOn, false), kQuadPop = g80::flow(g80::kQuadPop, false);
    bool any = false;
    int quad = 0;
    for (size_t i = 0; i < n; ++i) {
        if (L.code[i].kind == Kind::kNormal && L.code[i].bits == kQuadOn) ++quad;
        if (L.code[i].kind == Kind::kNormal && L.code[i].bits == kQuadPop) --quad;
        const LInst& br = L.code[i];
        if (quad || br.kind != Kind::kBra || !br.predicated() || refs[br.target] != 1) continue;
        const uint8_t cc = static_cast<uint8_t>((br.bits >> 39) & 0x1f), c = static_cast<uint8_t>((br.bits >> 44) & 3);
        if (cc >= 0x10 || cc == g80::kAlways) continue;
        const size_t le = label_at[br.target];
        if (le <= i) continue;
        const bool has_else = le > i + 1 && L.code[le - 1].kind == Kind::kBra && !L.code[le - 1].predicated();
        const size_t then_end = has_else ? le - 1 : le;
        uint32_t nl, ne;
        bool kl, ke;
        const size_t l_end = run(le, nl, kl);
        size_t e_lab = le, e_end = l_end;
        if (has_else) {
            e_lab = label_at[L.code[le - 1].target];
            if (e_lab < l_end || nl != 1 || kl) continue;
            e_end = run(e_lab, ne, ke);
        } else {
            ne = nl, ke = kl;
        }
        if (ke) continue;
        size_t blk = 0;
        while (lv.bstart[blk + 1] <= i) ++blk;
        live_in = &lv.lout[blk * lv.words], region = static_cast<uint32_t>(i + 1);
        const int nt = arm(i + 1, then_end), nel = has_else && nt >= 0 ? arm(l_end, e_lab) : 0;
        if (nt < 0 || nel < 0) continue;
        const int limit = uniform(i, c) ? 4 : 12;
        if (nt > limit || nel > limit || nt + nel == 0) continue;
        const bool joined = i > 0 && L.code[i - 1].kind == Kind::kJoinAt && in_run(e_lab, L.code[i - 1].target);
        if (ne != 1u + (joined ? 1u : 0u)) continue; // then's bra, or ours without else; the joinat
        const bool join_nop = e_end < n && L.code[e_end].kind == Kind::kNormal && L.code[e_end].bits == g80::set_join(g80::nop());
        if (joined != join_nop) continue;
        unsigned splits = 0; // each costs a copy; the branches, joinat and join go
        for (size_t k = i + 1; k < e_lab; ++k) splits += k < then_end || (has_else && k >= l_end) ? how[k] == 3 : 0;
        if (splits >= 1u + (has_else ? 1u : 0u) + (joined ? 2u : 0u)) continue;
        const Insn keep = ~(Insn{0x7f} << 39);
        auto pred = [&](size_t k, uint8_t pcc) {
            const Insn p = Insn{pcc} << 39 | Insn{c} << 44;
            if (how[k] == 1) L.code[k].bits = (L.code[k].bits & keep) | p;
            if (how[k] == 3) split[k] = 1, spred[k] = p; // the immediate form has no predicate field
        };
        for (size_t k = i + 1; k < then_end; ++k) pred(k, static_cast<uint8_t>(cc ^ 0xfu));
        if (has_else)
            for (size_t k = l_end; k < e_lab; ++k) pred(k, cc);
        drop[i] = 1, any = true;
        if (has_else) drop[le - 1] = 1;
        if (joined) drop[i - 1] = drop[e_end] = 1;
        for (size_t k = le; k < l_end; ++k) drop[k] = 1; // the labels were reached only from this IF
        for (size_t k = e_lab; k < e_end; ++k) drop[k] = 1;
        i = e_end;
    }
    if (!any) return nullptr;
    Vec<LInst> out;
    for (size_t i = 0; i < n; ++i) {
        if (drop[i]) continue;
        LInst in = L.code[i];
        if (split[i]) {
            const uint32_t t = L.vreg(1);
            if (L.vregs.failed()) return "out of memory";
            LInst imm = in, cp = in;
            imm.slot[0] = Ref{t, 0, 0};
            cp.bits = (g80::mov(0, 0) & ~(Insn{0x7f} << 39)) | spred[i], cp.slot[1] = Ref{t, 0, 0};
            if (!out.push(imm)) return "out of memory";
            in = cp;
        }
        if (!out.push(in)) return "out of memory";
    }
    L.code = static_cast<Vec<LInst>&&>(out);
    return nullptr;
}

// Copies into and out of texture tuples (Mesa nv50 RA coalesces the TEX operands with their values):
// "op $r ..; mov tuple.k $r" with $r dead after the copy becomes "op tuple.k ..", and "mov $d tuple.k" with the
// uses of $d in the block before $d dies renamed to tuple.k disappears. Only within a block and only for values
// that die there, so no live range grows beyond what the copies already held.
const char* tuple_moves(Lir& L, bool results) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    const size_t nv = L.vregs.size(), n = L.code.size();
    Vec<uint8_t> pinned, drop, touched;
    if (!pinned.resize(nv) || !drop.resize(n) || !touched.resize(nv)) return "out of memory";
    for (uint8_t& x : pinned) x = 0;
    for (uint8_t& x : touched) x = 0;
    for (uint8_t& x : drop) x = 0;
    for (const uint32_t v : L.imp) pinned[v] = 1;
    const g80::Insn kMov = g80::mov(0, 0);
    auto scalar = [&](const Ref& r) { return r.v != kNoV && !r.sub && !r.half && L.vregs[r.v].size == 1 && L.vregs[r.v].fixed < 0 && !pinned[r.v]; };
    auto reads = [&](const LInst& in, uint32_t v) {
        bool u = false;
        for_uses(L, in, [&](uint32_t x) { u |= x == v; });
        return u;
    };
    auto writes = [&](const LInst& in, uint32_t v) {
        bool d = false;
        for_defs(in, [&](uint32_t x) { d |= x == v; });
        return d;
    };
    // v holds no value needed after instruction i of block b: killed later in the block before a read, or not live out
    auto dead_after = [&](size_t b, uint32_t i, uint32_t v, uint32_t& stop) {
        const uint32_t end = lv.bstart[b + 1];
        for (uint32_t j = i + 1; j < end; ++j) {
            const LInst& in = L.code[j];
            if (drop[j]) continue;
            if (reads(in, v)) return false;
            if (writes(in, v)) {
                stop = j;
                return !in.partial && !in.predicated();
            }
        }
        stop = end;
        return !((lv.lout[b * lv.words + v / 32] >> (v % 32)) & 1);
    };
    bool any = false;
    for (size_t b = 0; b < lv.nb; ++b)
        for (uint32_t i = lv.bstart[b]; i < lv.bstart[b + 1]; ++i) {
            LInst& mv = L.code[i];
            if (mv.kind != Kind::kNormal || mv.bits != kMov || mv.defs != 1 || mv.predicated()) continue;
            const Ref d = mv.slot[0], s = mv.slot[1];
            if (d.v == kNoV || s.v == kNoV || d.half || s.half) continue;
            uint32_t stop;
            if (L.vregs[d.v].size > 1 && scalar(s)) { // argument: the def of s writes the component
                uint32_t j = i;
                while (j-- > lv.bstart[b] && !writes(L.code[j], s.v) && !reads(L.code[j], d.v)) {}
                if (j + 1 == lv.bstart[b] || j >= i) continue;
                LInst& x = L.code[j];
                if (x.kind != Kind::kNormal || x.defs != 1 || x.slot[0].v != s.v || x.slot[0].sub || x.partial || x.predicated() ||
                    drop[j] || reads(x, d.v) || !dead_after(b, i, s.v, stop))
                    continue;
                bool other = false; // s read only by the copy since its def
                for (uint32_t k = j + 1; k < i && !other; ++k) other = reads(L.code[k], s.v);
                for (unsigned k = 1; k < kSlots && !other; ++k) other = x.slot[k].v == s.v;
                if (other) continue;
                x.slot[0] = Ref{d.v, d.sub, 0};
                drop[i] = 1, touched[d.v] = 1, any = true;
            } else if (results && L.vregs[s.v].size > 1 && scalar(d) && !mv.partial) { // result: uses of d read the component
                // reads of d up to its next full write (renamed there too) or the block end, where d must be dead;
                // the tuple unwritten meanwhile
                const uint32_t end = lv.bstart[b + 1];
                bool ok = true;
                stop = end;
                for (uint32_t k = i + 1; k < end && ok; ++k) {
                    if (drop[k]) continue;
                    const LInst& x = L.code[k];
                    if (writes(x, d.v)) {
                        stop = k;
                        ok = !x.partial && !x.predicated() && !writes(x, s.v);
                        break;
                    }
                    ok = !writes(x, s.v);
                }
                if (ok && stop == end) ok = !((lv.lout[b * lv.words + d.v / 32] >> (d.v % 32)) & 1);
                if (!ok) continue;
                for (uint32_t k = i + 1; k <= stop && k < end; ++k)
                    for (unsigned sl = 0; sl < kSlots; ++sl) {
                        Ref& r = L.code[k].slot[sl];
                        if (r.v == d.v && !((L.code[k].defs >> sl) & 1)) r = Ref{s.v, static_cast<uint8_t>(s.sub + r.sub), r.half};
                    }
                drop[i] = 1, any = true;
            }
        }
    if (!any) return nullptr;
    size_t w = 0;
    for (size_t i = 0; i < n; ++i)
        if (!drop[i]) L.code[w++] = L.code[i];
    if (!L.code.resize(w)) return "out of memory";
    // The first write of a tuple whose arguments moved starts its value, the later ones keep the other components
    for (LInst& in : L.code)
        if ((in.defs & 1) && in.slot[0].v != kNoV && touched[in.slot[0].v] && in.kind == Kind::kNormal) {
            in.partial = touched[in.slot[0].v] == 2 || in.partial;
            if (touched[in.slot[0].v] == 1) in.partial = false, touched[in.slot[0].v] = 2;
        }
    return nullptr;
}

namespace {
bool reads_c(const LInst& in, uint8_t c) { return in.predicated() && ((in.bits >> 44) & 3) == c; }
bool writes_c(const LInst& in, uint8_t c) {
    const uint32_t l = lo(in.bits), h = hi(in.bits);
    return in.kind == Kind::kNormal && (l & 3) == 1 && (h & 3) != 3 && (h & 0x40) && ((h >> 4) & 3) == c;
}

// "set $c # ne u32 $r 0" after the set that wrote $r in the block moves onto that set when nothing in between
// reads or writes the $c; the set keeps $r if anything else reads it
const char* fuse_tests(Lir& L) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    Vec<uint32_t> live;
    Vec<uint8_t> drop;
    if (!live.resize(lv.words) || !drop.resize(L.code.size())) return "out of memory";
    for (uint8_t& d : drop) d = 0;
    bool any = false;
    for (size_t b = 0; b < lv.nb; ++b) {
        for (size_t w = 0; w < lv.words; ++w) live[w] = lv.lout[b * lv.words + w];
        for (uint32_t i = lv.bstart[b + 1]; i-- > lv.bstart[b];) {
            LInst& y = L.code[i];
            const int c = y.kind == Kind::kNormal ? ne0_test(y.bits) : -1;
            const Ref r = y.slot[1];
            if (c >= 0 && r.v != kNoV && !r.sub && !r.half && L.vregs[r.v].fixed < 0) {
                bool used = (live[r.v / 32] >> (r.v % 32)) & 1;
                for (uint32_t j = i; j-- > lv.bstart[b];) {
                    LInst& x = L.code[j];
                    bool def = false;
                    for_defs(x, [&](uint32_t v) { def |= v == r.v; });
                    if (def) {
                        if (is_set(x.bits) && x.kind == Kind::kNormal && x.defs == 1 && !x.partial && x.slot[0].v == r.v &&
                            !x.slot[0].sub && !x.slot[0].half) {
                            x.bits = g80::cwrite(used ? x.bits : g80::discard_dst(x.bits), static_cast<uint8_t>(c));
                            if (!used) x.slot[0] = Ref{}, x.defs = 0;
                            drop[i] = 1, any = true;
                        }
                        break;
                    }
                    if (reads_c(x, static_cast<uint8_t>(c)) || writes_c(x, static_cast<uint8_t>(c)) || x.kind != Kind::kNormal) break;
                    for_uses(L, x, [&](uint32_t v) { used |= v == r.v; });
                }
            }
            if (drop[i]) continue;
            for_defs(y, [&](uint32_t v) {
                if (!y.partial && !y.predicated()) live[v / 32] &= ~(1u << (v % 32));
            });
            for_uses(L, y, [&](uint32_t v) { live[v / 32] |= 1u << (v % 32); });
        }
    }
    if (!any) return nullptr;
    size_t w = 0;
    for (size_t i = 0; i < L.code.size(); ++i)
        if (!drop[i]) L.code[w++] = L.code[i];
    return L.code.resize(w) ? nullptr : "out of memory";
}
// A compare into $c equal to the last write of that $c in the block, with its operands unchanged since, goes
// (IFs on one condition each test it again)
const char* redundant_tests(Lir& L) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    Vec<uint8_t> drop;
    if (!drop.resize(L.code.size())) return "out of memory";
    for (uint8_t& d : drop) d = 0;
    bool any = false;
    for (size_t b = 0; b < lv.nb; ++b) {
        uint32_t last[4] = {~0u, ~0u, ~0u, ~0u}; // per $c: the flag-only compare that wrote it last
        for (uint32_t i = lv.bstart[b]; i < lv.bstart[b + 1]; ++i) {
            const LInst& in = L.code[i];
            const bool test = in.kind == Kind::kNormal && in.defs == 0 && !in.predicated() && (lo(in.bits) & 3) == 1 &&
                              (hi(in.bits) & 3) != 3 && (hi(in.bits) & 0x48) == 0x48 && (lo(in.bits) >> 28 == 0x3 || lo(in.bits) >> 28 == 0xb);
            const uint8_t c = static_cast<uint8_t>((hi(in.bits) >> 4) & 3);
            if (test && last[c] != ~0u) {
                const LInst& p = L.code[last[c]];
                bool same = p.bits == in.bits;
                for (unsigned k = 0; k < kSlots && same; ++k)
                    same = p.slot[k].v == in.slot[k].v && p.slot[k].sub == in.slot[k].sub && p.slot[k].half == in.slot[k].half;
                if (same) {
                    drop[i] = 1, any = true;
                    continue;
                }
            }
            for (uint8_t k = 0; k < 4; ++k)
                if (writes_c(in, k)) last[k] = ~0u;
            for_defs(in, [&](uint32_t v) {
                for (uint32_t& l : last)
                    for (unsigned k = 0; l != ~0u && k < kSlots; ++k)
                        if (L.code[l].slot[k].v == v) l = ~0u;
            });
            if (test) last[c] = i;
        }
    }
    if (!any) return nullptr;
    size_t w = 0;
    for (size_t i = 0; i < L.code.size(); ++i)
        if (!drop[i]) L.code[w++] = L.code[i];
    return L.code.resize(w) ? nullptr : "out of memory";
}
} // namespace

// "set $r cc a b; set $c # ne u32 $r 0" with $r dead after the test becomes "set $c # cc a b": the set results
// are 0 / ~0, so the flags of either agree (Mesa nv50 emits the compare into $c directly)
const char* fuse_conditions(Lir& L) {
    // "set $r cc a b; not $s $r" becomes "set $s !cc a b" (floats: the unordered results flip as well)
    const char* e = fuse_pairs(
        L, 6, [](const LInst& x, const LInst& y) { return is_set(x.bits) && y.bits == g80::inot(0, 0); },
        [](LInst& x, const LInst& y) {
            x.bits ^= Insn{(lo(x.bits) >> 28) == 0x3 ? 0x7u : 0xfu} << 46;
            x.slot[0] = y.slot[0];
        });
    if (e) return e;
    // "(p) op $a ...; (p) mov $c $a" (an if-converted arm result and its commit) becomes "(p) op $c ..."
    e = fuse_pairs(
        L, 2,
        [](const LInst& x, const LInst& y) {
            const Insn pm = Insn{0x7f} << 39;
            return x.predicated() && y.predicated() && (x.bits & pm) == (y.bits & pm) && pure(x.bits) &&
                   (y.bits & ~pm) == (g80::mov(0, 0) & ~pm) && !y.partial;
        },
        [](LInst& x, const LInst& y) { x.slot[0] = y.slot[0]; });
    if (e) return e;
    if ((e = fuse_tests(L))) return e;
    return redundant_tests(L);
}

// "op $r ...; ...; st b32 o[w] $r" in one block, with $r read only by the store and dead after it, becomes
// "op o[w] ..." when nothing in between writes o[w] (Mesa nv50: add f32 o[0x30] ..., mov b32 o[0x10] a[0x0])
const char* fuse_outputs(Lir& L) {
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    Vec<uint32_t> live, into, pend; // into[y] = 1 + index of the instruction taking store y over, ~0 for it; pend its word
    if (!live.resize(lv.words) || !into.resize(L.code.size()) || !pend.resize(L.code.size())) return "out of memory";
    for (uint32_t& t : into) t = 0;
    bool any = false;
    auto writes_o = [](const LInst& in, int w) {
        const uint32_t h = hi(in.bits);
        return st_o_word(in) == w || ((lo(in.bits) & 3) == 1 && (h & 3) != 3 && (h & 8) &&
                                      static_cast<int>((lo(in.bits) >> g80::kPosD) & 0x7f) == w);
    };
    for (size_t b = 0; b < lv.nb; ++b) {
        for (size_t w = 0; w < lv.words; ++w) live[w] = lv.lout[b * lv.words + w];
        for (uint32_t i = lv.bstart[b + 1]; i-- > lv.bstart[b];) {
            const LInst& y = L.code[i];
            const int word = st_o_word(y);
            const uint32_t r = y.slot[3].v;
            if (word >= 0 && word < 0x7f && r != kNoV && !y.slot[3].sub && !y.slot[3].half && L.vregs[r].fixed < 0 &&
                L.vregs[r].size == 1 && !((live[r / 32] >> (r % 32)) & 1)) {
                for (uint32_t j = i; j-- > lv.bstart[b];) {
                    const LInst& x = L.code[j];
                    bool reads = false, defs = false;
                    for_uses(L, x, [&](uint32_t v) { reads |= v == r; });
                    for_defs(x, [&](uint32_t v) { defs |= v == r; });
                    if (defs) {
                        if (!reads && x.defs == 1 && x.slot[0].v == r && !x.slot[0].sub && !x.slot[0].half && !x.partial &&
                            !into[j] && out_capable(x.bits))
                            into[i] = j + 1, into[j] = ~0u, pend[j] = uint32_t(word), any = true;
                        break;
                    }
                    if (reads || writes_o(x, word) || (into[j] == ~0u && pend[j] == uint32_t(word))) break;
                }
            }
            for_defs(y, [&](uint32_t v) {
                if (!y.partial && !y.predicated()) live[v / 32] &= ~(1u << (v % 32));
            });
            for_uses(L, y, [&](uint32_t v) { live[v / 32] |= 1u << (v % 32); });
        }
    }
    if (!any) return nullptr;
    for (size_t i = 0; i < L.code.size(); ++i)
        if (into[i] && into[i] != ~0u) {
            LInst& x = L.code[into[i] - 1];
            x.bits |= Insn{8} << 32 | Insn{static_cast<uint32_t>(st_o_word(L.code[i]))} << g80::kPosD;
            x.slot[0] = Ref{}, x.defs = 0;
        }
    size_t w = 0;
    for (size_t i = 0; i < L.code.size(); ++i)
        if (!into[i] || into[i] == ~0u) L.code[w++] = L.code[i];
    return L.code.resize(w) ? nullptr : "out of memory";
}

// Immediates and c[] words loaded into a register inside a loop are loaded in front of the outermost loop entered
// only through its top that keeps the register peak of the program; the loads of one constant there become one
const char* hoist_consts(Lir& L) {
    const size_t n = L.code.size();
    // registers live after each instruction and their peak
    Vec<uint32_t> pr, live;
    Live lv;
    if (const char* e = liveness(L, lv)) return e;
    if (!pr.resize(n) || !live.resize(lv.words)) return "out of memory";
    uint32_t peak = 0;
    for (size_t b = 0; b < lv.nb; ++b) {
        uint32_t cnt = 0;
        for (size_t w = 0; w < lv.words; ++w) live[w] = lv.lout[b * lv.words + w];
        for (uint32_t v = 0; v < L.vregs.size(); ++v)
            if ((live[v / 32] >> (v % 32)) & 1) cnt += L.vregs[v].size;
        for (uint32_t i = lv.bstart[b + 1]; i-- > lv.bstart[b];) {
            const LInst& in = L.code[i];
            pr[i] = cnt, peak = cnt > peak ? cnt : peak;
            for_defs(in, [&](uint32_t v) {
                if (!in.partial && !in.predicated() && ((live[v / 32] >> (v % 32)) & 1))
                    live[v / 32] &= ~(1u << (v % 32)), cnt -= L.vregs[v].size;
            });
            for_uses(L, in, [&](uint32_t v) {
                if (!((live[v / 32] >> (v % 32)) & 1)) live[v / 32] |= 1u << (v % 32), cnt += L.vregs[v].size;
            });
        }
    }
    Vec<uint8_t> ndef, ends;
    Vec<uint32_t> pos, to, map, loops;
    if (!ends.resize(n) || !ndef.resize(L.vregs.size()) || !pos.resize(L.labels) || !to.resize(n) || !map.resize(L.vregs.size())) return "out of memory";
    for (uint8_t& d : ndef) d = 0;
    for (size_t i = 0; i < n; ++i) {
        to[i] = kNoV, ends[i] = 0;
        if (L.code[i].kind == Kind::kLabel) pos[L.code[i].target] = static_cast<uint32_t>(i);
        for_defs(L.code[i], [&](uint32_t v) { ndef[v] += ndef[v] < 2; });
    }
    bool any = false;
    // loops: backward branches to a label placed after a fall through and reached from nowhere else outside
    for (size_t e = 0; e < n; ++e) {
        const LInst& b = L.code[e];
        if (b.kind != Kind::kBra || pos[b.target] >= e) continue;
        const uint32_t s = pos[b.target];
        if (!s || ends_block(L.code[s - 1].kind)) continue;
        bool ok = true;
        for (size_t k = 0; k < n && ok; ++k) {
            const Kind kk = L.code[k].kind;
            if ((k < s || k > e) && (kk == Kind::kBra || kk == Kind::kBrk || kk == Kind::kJoinAt || kk == Kind::kPreBrk))
                ok = pos[L.code[k].target] < s || pos[L.code[k].target] > e;
        }
        for (size_t i = s + 1; i < e && ok; ++i)
            if (const_load(L, L.code[i]) && ndef[L.code[i].slot[0].v] == 1) to[i] = 0;
        if (ok) loops.push(s), loops.push(static_cast<uint32_t>(e));
    }
    // a peak that keeps the warps per multiprocessor: 8192 registers, at most 24 warps of 32 threads (G80 / G86)
    auto warps = [](uint32_t r) { return r ? (256 / r < 24 ? 256 / r : 24) : 24; };
    for (const uint32_t w = warps(peak); warps(peak + 1) == w && peak < g80::kMaxGpr;) ++peak;
    // outermost first, a loop's constants as long as the register peak holds; one register per distinct constant
    for (size_t i = 0; i < n; ++i) {
        if (to[i] == kNoV) continue;
        uint32_t best = kNoV, best_e = 0;
        for (size_t k = 0; k < loops.size(); k += 2) {
            const uint32_t s = loops[k], e = loops[k + 1];
            if (s >= i || e <= i || (best != kNoV && s >= best)) continue;
            bool dup = false;
            for (size_t j = s + 1; j < i && !dup; ++j)
                dup = to[j] == s && ends[j] && L.code[j].bits == L.code[i].bits;
            uint32_t m = 0;
            for (size_t j = s; j <= e && !dup; ++j) m = pr[j] > m ? pr[j] : m;
            if (dup || m < peak) best = s, best_e = e;
        }
        to[i] = best;
        if (best == kNoV) continue;
        ends[i] = 1, any = true;
        bool dup = false;
        for (size_t j = best + 1; j < i && !dup; ++j) dup = to[j] == best && j != i && L.code[j].bits == L.code[i].bits;
        if (!dup)
            for (size_t j = best; j <= best_e; ++j) ++pr[j];
    }
    if (loops.failed()) return "out of memory";
    if (!any) return nullptr;
    Vec<LInst> out;
    Vec<uint32_t> first; // hoisted loads of the current target: code index of each distinct constant
    if (!out.reserve(n)) return "out of memory";
    for (uint32_t v = 0; v < map.size(); ++v) map[v] = v;
    // hoisted loads per target position, in code order
    Vec<uint32_t> order;
    for (size_t i = 0; i < n; ++i)
        if (to[i] != kNoV) order.push(static_cast<uint32_t>(i));
    sort_idx(order.data(), order.size(), [&](uint32_t i) { return uint64_t{to[i]} << 32 | i; });
    size_t oi = 0;
    for (size_t i = 0; i < n; ++i) {
        first.clear();
        for (; oi < order.size() && to[order[oi]] == i; ++oi) {
            const LInst& c = L.code[order[oi]];
            bool dup = false;
            for (const uint32_t f : first)
                if (L.code[f].bits == c.bits) map[c.slot[0].v] = L.code[f].slot[0].v, dup = true;
            if (!dup) first.push(order[oi]), out.push(c);
        }
        if (to[i] == kNoV) out.push(L.code[i]);
    }
    if (out.failed() || order.failed() || first.failed()) return "out of memory";
    L.code = static_cast<Vec<LInst>&&>(out);
    rename(L, map);
    return nullptr;
}

// A constant loaded again in one block (IF arms merged by if_convert, hoisted loads) reads the first load's register
const char* same_consts(Lir& L) {
    Vec<uint8_t> ndef, drop;
    Vec<uint32_t> map, seen;
    if (!def_counts(L, ndef) || !map.resize(L.vregs.size()) || !drop.resize(L.code.size())) return "out of memory";
    for (uint32_t v = 0; v < map.size(); ++v) map[v] = v;
    bool any = false;
    for (size_t i = 0; i < L.code.size(); ++i) {
        const LInst& in = L.code[i];
        drop[i] = 0;
        if (in.kind == Kind::kLabel || (i && ends_block(L.code[i - 1].kind))) seen.clear();
        if (!const_load(L, in) || ndef[in.slot[0].v] != 1) continue;
        for (const uint32_t k : seen)
            if (L.code[k].bits == in.bits) map[in.slot[0].v] = L.code[k].slot[0].v, drop[i] = 1, any = true;
        if (!drop[i] && !seen.push(static_cast<uint32_t>(i))) return "out of memory";
    }
    if (!any) return nullptr;
    size_t w = 0;
    for (size_t i = 0; i < L.code.size(); ++i)
        if (!drop[i]) L.code[w++] = L.code[i];
    if (!L.code.resize(w)) return "out of memory";
    rename(L, map);
    return nullptr;
}

// Keep independent texture fetches in flight together. Pull each fetch and its contiguous
// coordinate setup over independent multiply/adds, before assigning physical registers.
void early_tex(Lir& L) {
    // Only unpredicated long forms with a single register destination. Exclude
    // join/exit, condition writes, output stores and precolored register aliases.
    auto plain = [&](const LInst& i) {
        if (i.kind != Kind::kNormal || i.defs != 1 || i.imp_n || i.slot[0].v == kNoV ||
            (lo(i.bits) & 3) != 1 || (hi(i.bits) & 0x4bu) || g80::predicated(i.bits)) return false;
        for (const Ref& r : i.slot)
            if (r.v != kNoV && L.vregs[r.v].fixed >= 0) return false;
        return true;
    };
    for (size_t end = 0; end < L.code.size(); ++end) {
        const LInst& tex = L.code[end];
        if (!plain(tex) || !tex.partial || lo(tex.bits) >> 28 != 0xf || (hi(tex.bits) & 0x80000000u)) continue;
        // Bound both the setup group and the distance moved to limit register pressure.
        size_t start = end;
        while (start && end - start < 8) {
            const LInst& i = L.code[start - 1];
            if (!plain(i) || (i.bits != g80::mov(0, 0) && lo(i.bits) >> 28 != 8)) break;
            --start;
        }
        size_t at = start;
        while (at && start - at < 12) {
            const LInst& a = L.code[at - 1];
            const uint32_t op = lo(a.bits) >> 28;
            if (!plain(a) || a.partial || (op != 0xc && op != 0xe) || (hi(a.bits) & 0xe0000000u)) break;
            // Check RAW, WAR and WAW on whole tuples, including partial writes.
            bool dep = false;
            for (size_t j = start; j <= end; ++j) {
                const LInst& b = L.code[j];
                for (unsigned k = 0; k < kSlots; ++k)
                    dep |= a.slot[0].v == b.slot[k].v || b.slot[0].v == a.slot[k].v;
            }
            if (dep) break;
            --at;
        }
        if (at == start) continue;
        for (size_t j = start; j <= end; ++j) {
            const LInst tmp = L.code[j];
            for (size_t k = j; k > at; --k) L.code[k] = L.code[k - 1];
            L.code[at++] = tmp;
        }
    }
}

} // namespace fb::nvt::cg
