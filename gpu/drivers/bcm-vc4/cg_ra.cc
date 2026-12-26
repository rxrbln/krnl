// VideoCore IV shader compiler: dead code removal and register allocation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/cg.h"
#include "drivers/bcm-common/cg_color.h"

namespace fb::vc4::cg {

template <class Fn> void each_use(const Inst& i, Fn fn) {
    for (int s = 0; s < num_src(i); ++s)
        if (i.src[s].k == Opd::K::kV) fn(i.src[s].v);
    if (keeps_old(i)) fn(i.dst.v);
}
template <class Fn> void each_def(const Inst& i, Fn fn) {
    if (i.kind == Inst::Kind::kAlu && i.dst.k == Dst::K::kV) fn(i.dst.v);
}
static bool kills(const Inst& i) { return !keeps_old(i); }
static uint32_t branch_target(const Inst& i) { return i.kind == Inst::Kind::kBranch ? i.target : bcm::cg::kNoTarget; }
static bool falls_through(const Func& f, uint32_t b) {
    const uint32_t e = f.block_end(b);
    if (e == f.block_start[b]) return true;
    const Inst& l = f.code[e - 1];
    if (l.kind == Inst::Kind::kBranch) return l.bcond != qpu::BrCond::kAlways;
    return !(l.kind == Inst::Kind::kSig && l.sig == qpu::Sig::kEnd);
}

namespace {

using gpu::Vec;

bool reads_fifo(const Inst& i) {
    bool r = false;
    for (int s = 0; s < num_src(i); ++s) r |= i.src[s].k == Opd::K::kFifo;
    return r;
}
bool pure(const Inst& i) { return i.kind == Inst::Kind::kAlu && i.dst.k == Dst::K::kV && !i.sf && !reads_fifo(i); }

} // namespace

bool prepare(Func& f, Vec<uint8_t>& read, const char** why) {
    *why = "out of memory";
    const uint32_t nv = static_cast<uint32_t>(f.vregs.size());
    {
        bcm::cg::Live live;
        if (!live.run(f)) return false;
        Vec<Inst> code;
        for (uint32_t v = 0; v < nv; ++v) {
            if (!bcm::cg::test(live.in.set(0), v) || f.vregs[v].fixed >= 0) continue;
            Inst i;
            i.unit = Unit::kMov, i.dst = dvreg(v), i.src[0] = simm(0);
            if (!code.push(i)) return false;
        }
        if (const uint32_t n = static_cast<uint32_t>(code.size())) {
            if (!code.append(f.code.data(), f.code.size())) return false;
            f.code = static_cast<Vec<Inst>&&>(code);
            for (uint32_t b = 1; b < f.blocks(); ++b) f.block_start[b] += n;
        }
    }
    if (!read.resize(nv)) return false;
    Vec<uint8_t> gone;
    Vec<uint64_t> live;
    for (bool changed = true; changed;) {
        changed = false;
        for (uint8_t& r : read) r = 0;
        bcm::cg::Live sets;
        gone.clear();
        if (!gone.resize(f.code.size()) || !sets.run(f) || !live.resize(sets.in.words)) return false;
        for (uint32_t b = 0; b < f.blocks(); ++b) {
            for (uint32_t w = 0; w < sets.in.words; ++w) live[w] = sets.out.set(b)[w];
            bool r4 = false, flags = true; // of the instructions behind; the flags may be for the next block
            for (uint32_t i = f.block_end(b); i-- > f.block_start[b];) {
                Inst& x = f.code[i];
                const bool alu = x.kind == Inst::Kind::kAlu, value = alu && x.dst.k == Dst::K::kV;
                const bool sfu = alu && x.dst.k == Dst::K::kPeri && qpu::is_sfu(static_cast<uint8_t>(x.dst.v));
                const bool dead = value && !bcm::cg::test(live.data(), x.dst.v);
                bool drop = (dead && pure(x)) || (sfu && !r4);
                drop |= alu && x.sf && !flags && x.dst.k == Dst::K::kNop && !reads_fifo(x);
                if (drop) {
                    gone[i] = 1, changed = true;
                    continue;
                }
                if (dead) x.dst = Dst{}, x.pack = Pack::kNone; // the hardware counts what is read
                if (sfu || (x.kind == Inst::Kind::kSig && (x.sig == qpu::Sig::kLdtmu0 || x.sig == qpu::Sig::kColorLoad))) r4 = false;
                for (int s = 0; s < num_src(x); ++s) r4 |= x.src[s].k == Opd::K::kR4;
                if (x.sf) flags = false;
                if ((alu && x.cond != Cond::kAlways) || x.kind == Inst::Kind::kBranch) flags = true;
                if (kills(x)) each_def(x, [&](uint32_t v) { bcm::cg::del(live.data(), v); });
                each_use(x, [&](uint32_t v) { bcm::cg::add(live.data(), v), read[v] = 1; });
            }
        }
        if (changed && !bcm::cg::compact(f, gone)) return false;
    }
    return true;
}

bool allocate(const Func& f, bool threaded, Vec<Loc>& loc, const char** why) {
    *why = "out of memory";
    const uint32_t nv = static_cast<uint32_t>(f.vregs.size()), per_file = threaded ? 16 : 32;
    constexpr uint32_t kAccs = 3;
    Vec<uint8_t> no_acc;
    Vec<int16_t> at;
    if (!no_acc.resize(nv) || !at.resize(nv) || !loc.resize(nv)) return false;
    bcm::cg::Graph g;
    const bool built = g.build(f, [&](const Inst& x, const uint64_t* live, uint32_t words) {
        // Accumulators do not survive a thread switch, r3 is not among them
        if (threaded && x.kind == Inst::Kind::kSig && (x.sig == qpu::Sig::kThrsw || x.sig == qpu::Sig::kLastThrsw))
            bcm::cg::each_bit(live, words, [&](uint32_t v) { no_acc[v] = 1; });
    });
    if (!built) return false;
    // Operands of one instruction read best from different files, and file A next to a small immediate
    Vec<uint32_t> first, mate;
    Vec<int8_t> want_a;
    if (!first.resize(nv + 1) || !want_a.resize(nv)) return false;
    auto pairs = [&](auto fn) {
        for (const Inst& i : f.code) {
            if (num_src(i) != 2) continue;
            const Opd &a = i.src[0], &b = i.src[1];
            if (a.k == Opd::K::kV && b.k == Opd::K::kV && a.v != b.v) fn(a.v, b.v), fn(b.v, a.v);
            if (a.k == Opd::K::kV && b.k == Opd::K::kImm) want_a[a.v] = 1;
            if (b.k == Opd::K::kV && a.k == Opd::K::kImm) want_a[b.v] = 1;
        }
    };
    pairs([&](uint32_t v, uint32_t) { ++first[v + 1]; });
    for (uint32_t v = 0; v < nv; ++v) first[v + 1] += first[v];
    Vec<uint32_t> fill;
    if (!mate.resize(first[nv]) || !fill.resize(nv)) return false;
    pairs([&](uint32_t v, uint32_t o) { mate[first[v] + fill[v]++] = o; });

    for (uint32_t v = 0; v < nv; ++v) at[v] = f.vregs[v].fixed;
    auto choices = [&](uint32_t v) -> uint32_t {
        if (f.vregs[v].flags & kAccOnly) return kAccs;
        if (f.vregs[v].flags & kFileA) return per_file;
        return 2 * per_file + (no_acc[v] ? 0 : kAccs);
    };
    bool oom = false;
    const bool ok = g.color(choices, [&](uint32_t v) { return f.vregs[v].fixed >= 0; }, [&](uint32_t v) {
        uint32_t used[3] = {}; // file A, file B, accumulators
        g.each(v, [&](uint32_t n) {
            if (at[n] >= 0) used[at[n] >> 5] |= 1u << (at[n] & 31);
        });
        const uint32_t files = per_file == 32 ? ~0u : (1u << per_file) - 1u;
        const uint32_t acc = ~used[2] & ((1u << kAccs) - 1u), a = ~used[0] & files, b = ~used[1] & files;
        const uint8_t fl = f.vregs[v].flags;
        int pick = -1;
        if (!(fl & kFileA) && (!no_acc[v] || (fl & kAccOnly)) && acc) {
            pick = Loc::kAcc + __builtin_ctz(acc);
        } else if (!(fl & kAccOnly)) {
            int like_a = want_a[v];
            for (uint32_t e = first[v]; e < first[v + 1]; ++e)
                if (const int m = at[mate[e]]; m >= 0 && m < Loc::kAcc) like_a += m < Loc::kB ? -2 : 2;
            const bool use_a = a && ((fl & kFileA) || !b || like_a > 0 || (!like_a && __builtin_popcount(a) >= __builtin_popcount(b)));
            if (use_a) pick = __builtin_ctz(a);
            else if (b && !(fl & kFileA)) pick = Loc::kB + __builtin_ctz(b);
        }
        at[v] = static_cast<int16_t>(pick);
        return pick >= 0;
    }, oom);
    if (!ok) return *why = oom ? "out of memory" : "out of registers", false;
    for (uint32_t v = 0; v < nv; ++v) loc[v].n = at[v] < 0 ? Loc::kAcc : static_cast<uint8_t>(at[v]);
    return true;
}

} // namespace fb::vc4::cg
