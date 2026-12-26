// V3D shader compiler: liveness, dead code removal and graph colouring register allocation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "cg_lir.h"
#include "drivers/bcm-common/cg_color.h"

namespace fb::v3d::cg {

template <class Fn> void each_use(const Inst& i, Fn fn) {
    for (int s = 0; s < num_src(i); ++s)
        if (i.src[s].k == Opd::K::kV) fn(i.src[s].v);
    if (i.kind == Inst::Kind::kAlu && cond_write(i) && i.dst.k == Dst::K::kV) fn(i.dst.v);
}
template <class Fn> void each_def(const Inst& i, Fn fn) {
    if (i.kind == Inst::Kind::kAlu && i.dst.k == Dst::K::kV) fn(i.dst.v);
    if (i.kind == Inst::Kind::kSig && i.sig_dst.k == Dst::K::kV) fn(i.sig_dst.v);
}
static bool kills(const Inst& i) { return !(i.kind == Inst::Kind::kAlu && cond_write(i)); }
static uint32_t branch_target(const Inst& i) { return i.kind == Inst::Kind::kBranch ? i.target : bcm::cg::kNoTarget; }
static bool falls_through(const Func& f, uint32_t b) {
    const uint32_t e = f.block_end(b);
    if (e == f.block_start[b]) return true;
    const Inst& l = f.code[e - 1];
    if (l.kind == Inst::Kind::kBranch && l.bcond == qpu::BranchCond::kAlways) return false;
    return !(l.kind == Inst::Kind::kSig && (l.flags & kThrend));
}

namespace {

using bcm::cg::Live;
using gpu::Vec;

bool pure(const Inst& i) {
    if (i.kind != Inst::Kind::kAlu || i.dst.k != Dst::K::kV) return false;
    if (i.pf != qpu::PushFlag::kNone || i.uf != qpu::UpdateFlag::kNone) return false;
    if (i.flags & (kTmu | kRtop)) return false;
    return !(i.flags & kVpm) || (i.unit == Unit::kAdd && i.aop == AddOp::kLdvpmvIn);
}

bool dce(Func& f) {
    Vec<uint32_t> uses;
    Vec<uint8_t> gone;
    if (!uses.resize(f.vregs.size()) || !gone.resize(f.code.size())) return false;
    for (bool changed = true; changed;) {
        changed = false;
        for (uint32_t& u : uses) u = 0;
        for (uint32_t i = 0; i < f.code.size(); ++i)
            if (!gone[i]) each_use(f.code[i], [&](uint32_t v) { ++uses[v]; });
        for (uint32_t i = 0; i < f.code.size(); ++i) {
            Inst& x = f.code[i];
            if (gone[i]) continue;
            if (pure(x) && !uses[x.dst.v]) {
                gone[i] = 1, changed = true;
            } else if (x.kind == Inst::Kind::kSig && x.sig_dst.k == Dst::K::kV && !uses[x.sig_dst.v]) {
                if (x.sig & qpu::sig::kLdunifrf) gone[i] = 1;
                else x.sig_dst = Dst{};
                changed = true;
            }
        }
    }
    return bcm::cg::compact(f, gone);
}

} // namespace

bool prepare(Func& f, const char** why) {
    Live live;
    if (!live.run(f)) return *why = "out of memory", false;
    // reads of never written values (variables written under a condition) start from 0
    Vec<Inst> init;
    const uint64_t* in0 = live.in.set(0);
    for (uint32_t v = 0; v < f.vregs.size(); ++v) {
        if (!bcm::cg::test(in0, v) || f.vregs[v].fixed >= 0) continue;
        Inst i;
        i.unit = Unit::kMov, i.dst = dvreg(v), i.src[0] = simm(0);
        if (!init.push(i)) return *why = "out of memory", false;
    }
    if (!init.empty()) {
        Vec<Inst> code;
        if (!code.append(init.data(), init.size()) || !code.append(f.code.data(), f.code.size()))
            return *why = "out of memory", false;
        f.code = static_cast<Vec<Inst>&&>(code);
        for (uint32_t b = 1; b < f.blocks(); ++b) f.block_start[b] += static_cast<uint32_t>(init.size());
    }
    if (!dce(f)) return *why = "out of memory", false;
    return true;
}

bool allocate(const Func& f, uint32_t threads, Vec<Loc>& loc, const char** why) {
    const uint32_t nv = static_cast<uint32_t>(f.vregs.size());
    const bool v71 = f.ver == qpu::kVer71;
    // 64 registers with one or two threads, 32 with four (Mesa vir_register_allocate.c)
    const uint32_t nrf = threads >= 4 ? 32 : 64, first_rf = v71 ? 1 : 0, nacc = v71 ? 0 : 5;
    constexpr uint32_t kAccBase = 64;
    Vec<uint8_t> rf_only;
    if (!rf_only.resize(nv)) return *why = "out of memory", false;
    for (uint32_t v = 0; v < nv; ++v) rf_only[v] = (f.vregs[v].flags & kRfOnly) || f.vregs[v].fixed >= 0;
    bcm::cg::Graph g;
    const bool built = g.build(f, [&](const Inst& x, const uint64_t* live, uint32_t words) {
        // accumulators do not survive a thread switch (Mesa qpu_schedule.c)
        if (x.kind == Inst::Kind::kSig && (x.sig & qpu::sig::kThrsw)) bcm::cg::each_bit(live, words, [&](uint32_t v) { rf_only[v] = 1; });
    });
    Vec<int16_t> color;
    if (!built || !color.resize(nv) || !loc.resize(nv)) return *why = "out of memory", false;
    for (uint32_t v = 0; v < nv; ++v) color[v] = f.vregs[v].fixed >= 0 ? f.vregs[v].fixed : -1;
    const uint32_t k_rf = nrf - first_rf, k_any = k_rf + nacc;
    bool oom = false;
    const bool ok = g.color([&](uint32_t v) { return rf_only[v] ? k_rf : k_any; }, [&](uint32_t v) { return f.vregs[v].fixed >= 0; },
                            [&](uint32_t v) {
        uint64_t used_rf = 0;
        uint32_t used_acc = 0;
        g.each(v, [&](uint32_t n) {
            const int c = color[n];
            if (c < 0) return;
            if (uint32_t(c) >= kAccBase) used_acc |= 1u << (c - kAccBase);
            else used_rf |= 1ull << c;
        });
        int pick = -1;
        if (!rf_only[v])
            for (uint32_t a = 0; a < nacc && pick < 0; ++a)
                if (!(used_acc >> a & 1)) pick = int(kAccBase + a);
        for (uint32_t r = first_rf; r < nrf && pick < 0; ++r)
            if (!(used_rf >> r & 1)) pick = int(r);
        color[v] = int16_t(pick);
        return pick >= 0;
    }, oom);
    if (!ok) return *why = oom ? "out of memory" : "register allocation failed (no spilling)", false;
    for (uint32_t v = 0; v < nv; ++v) {
        const int c = color[v] < 0 ? int(first_rf) : color[v];
        loc[v].acc = uint32_t(c) >= kAccBase;
        loc[v].n = uint8_t(loc[v].acc ? c - kAccBase : c);
    }
    return true;
}

} // namespace fb::v3d::cg
