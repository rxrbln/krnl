// VideoCore IV shader compiler: operand legalization, list scheduling with add/mul/signal pairing, layout and encoding
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/cg.h"

// Latencies follow the restrictions of the reference guide (page 37): a file register is readable in the second
// instruction after its write, accumulators, flags, r4 of a signal and r5 of a varying in the next one, r4 of the SFU in
// the third one, a rotation reads an accumulator from the second one on, VPM data in the fourth one after its setup.
namespace fb::vc4::cg {
namespace {

using gpu::Vec;
using qpu::Instr;
using qpu::Sig;
namespace rd = qpu::rd;
namespace wr = qpu::wr;

enum Res : uint32_t { kResR4 = Loc::kAcc + 4, kResR5, kResFlags, kResTmu, kResVpmRead, kResVpmWrite, kResTlb, kResVary, kResCount };

struct Out {
    Instr in;
    bool unif = false;
    Uniform u;
    uint32_t target = kNone; // block of a branch, or the one a stream reset belongs to
    bool reset = false;
};

struct Edge {
    uint32_t from, to;
    int32_t lat, weight; // cycles needed, and cycles the result is expected to take
};

bool is_switch(const Inst& i) { return i.kind == Inst::Kind::kSig && (i.sig == Sig::kThrsw || i.sig == Sig::kLastThrsw); }
bool is_end(const Inst& i) { return i.kind == Inst::Kind::kSig && i.sig == Sig::kEnd; }

struct Sched {
    const Func& f;
    const Vec<Loc>& loc;
    bool threaded;
    Vec<Out> o;
    int32_t unif_floor = 0;       // first instruction that may take a uniform
    int32_t avail[kResCount] = {}; // first instruction that may read the resource
    const char* why = nullptr;
    bool oom = false;

    Sched(const Func& fn, const Vec<Loc>& l, bool t) : f(fn), loc(l), threaded(t) {}

    int32_t size() const { return static_cast<int32_t>(o.size()); }
    bool fail(const char* w) {
        if (!why) why = w;
        return false;
    }
    void push(const Out& x) {
        if (!o.push(x)) oom = true;
    }
    void nop() { push(Out{}); }

    // Reads and writes of resources; a chain orders accesses to one peripheral
    struct Acc {
        struct { uint32_t r; int32_t extra; } rd[5];
        struct { uint32_t r; int32_t lat, weight; } wr[4];
        uint32_t nr = 0, nw = 0;
        void read(uint32_t r, int32_t extra = 0) { rd[nr++] = {r, extra}; }
        void write(uint32_t r, int32_t lat, int32_t weight = 0) { wr[nw++] = {r, lat, weight > lat ? weight : lat}; }
    };
    bool self_move(const Inst& i) const {
        return i.kind == Inst::Kind::kAlu && i.unit == Unit::kMov && i.dst.k == Dst::K::kV && i.src[0].k == Opd::K::kV && !i.sf &&
               i.src[0].up == Unpack::kNone && i.pack == Pack::kNone && loc[i.dst.v].n == loc[i.src[0].v].n;
    }
    Acc access(const Inst& i) const {
        Acc a;
        if (self_move(i)) return a;
        for (int s = 0; s < num_src(i); ++s) {
            const Opd& x = i.src[s];
            if (x.k == Opd::K::kV) a.read(loc[x.v].n, i.rot ? 1 : 0);
            else if (x.k == Opd::K::kR4) a.read(kResR4);
            else if (x.k == Opd::K::kR5) a.read(kResR5);
            else if (x.k == Opd::K::kPeri && x.v == rd::kMsRev) a.write(kResTlb, 1);
            else if (x.k == Opd::K::kFifo && x.v == rd::kVary) a.write(kResVary, 1), a.write(kResR5, 1);
            else if (x.k == Opd::K::kFifo) a.write(kResVpmRead, 1);
        }
        if (i.kind == Inst::Kind::kSig) {
            if (i.sig == Sig::kLdtmu0) a.write(kResTmu, 1), a.write(kResR4, 1);
            if (i.sig == Sig::kColorLoad) a.write(kResTlb, 1), a.write(kResR4, 1);
        }
        if (i.kind != Inst::Kind::kAlu) return a;
        if (i.cond != Cond::kAlways) a.read(kResFlags);
        if (i.sf) a.write(kResFlags, 1);
        if (i.dst.k == Dst::K::kV) {
            const Loc l = loc[i.dst.v];
            if (keeps_old(i)) a.read(l.n);
            a.write(l.n, l.acc() ? 1 : 2);
        } else if (i.dst.k == Dst::K::kPeri) {
            const uint8_t w = static_cast<uint8_t>(i.dst.v);
            if (qpu::is_sfu(w)) a.write(kResR4, 3);
            else if (qpu::is_tmu(w)) a.write(kResTmu, 1, w == wr::kTmu0S ? 20 : 1);
            else if (qpu::is_tlb(w) || w == wr::kStencil || w == wr::kMsRev) a.write(kResTlb, 1);
            else if (w == wr::kVpm) a.write(kResVpmWrite, 1);
            else if (w == wr::kVpmSetup) a.write(i.dst.file == 1 ? kResVpmRead : kResVpmWrite, i.dst.file == 1 ? 4 : 1);
        }
        return a;
    }

    // One QPU instruction being filled
    struct Slot {
        int32_t add = -1, mul = -1, sig = -1;
        bool empty() const { return add < 0 && mul < 0 && sig < 0; }
    };

    // Read ports and the unpack and pack mode that both operations share
    struct Ports {
        Instr& in;
        int32_t a = -1, b = -1, imm = -1;
        bool a_seen = false, a_float = false, r4_seen = false;
        Unpack a_up = Unpack::kNone, r4_up = Unpack::kNone;
        int32_t pm = -1;

        bool mode(int32_t want) {
            if (pm >= 0 && pm != want) return false;
            pm = want;
            return true;
        }
        bool port_a(uint8_t addr, Unpack up, bool fl, uint8_t& mux) {
            if (a >= 0 && (a != addr || a_up != up || (up != Unpack::kNone && a_float != fl))) return false;
            if (up != Unpack::kNone && !mode(0)) return false;
            a = addr, a_up = up, a_float = fl, mux = qpu::kMuxA;
            return true;
        }
        bool port_b(uint8_t addr, uint8_t& mux) {
            if (imm >= 0 || (b >= 0 && b != addr)) return false;
            b = addr, mux = qpu::kMuxB;
            return true;
        }
        bool small(uint8_t index) {
            if (b >= 0 || (imm >= 0 && imm != index)) return false;
            imm = index;
            return true;
        }
        bool take(const Opd& s, const Vec<Loc>& loc, bool fl, uint8_t& mux) {
            switch (s.k) {
            case Opd::K::kV: {
                const Loc l = loc[s.v];
                if (l.a()) return port_a(l.n, s.up, fl, mux);
                if (s.up != Unpack::kNone) return false;
                if (l.b()) return port_b(static_cast<uint8_t>(l.n - Loc::kB), mux);
                mux = static_cast<uint8_t>(l.n - Loc::kAcc);
                return true;
            }
            case Opd::K::kImm: mux = qpu::kMuxB; return small(static_cast<uint8_t>(s.v));
            case Opd::K::kR4:
                if (r4_seen && r4_up != s.up) return false;
                if (s.up != Unpack::kNone && !mode(1)) return false;
                r4_seen = true, r4_up = s.up, mux = qpu::kR4;
                return true;
            case Opd::K::kR5: mux = qpu::kR5; return true;
            case Opd::K::kPeri:
                return s.b ? port_b(static_cast<uint8_t>(s.v), mux) : port_a(static_cast<uint8_t>(s.v), Unpack::kNone, fl, mux);
            case Opd::K::kUnif: return port_b(rd::kUnif, mux) || port_a(rd::kUnif, Unpack::kNone, fl, mux);
            case Opd::K::kFifo: return port_b(static_cast<uint8_t>(s.v), mux) || port_a(static_cast<uint8_t>(s.v), Unpack::kNone, fl, mux);
            case Opd::K::kNone: break;
            }
            return false;
        }
    };

    bool build(const Slot& s, Out& x) const {
        x = Out{};
        Instr& in = x.in;
        Ports p{in};
        const Inst* const op[2] = {s.add >= 0 ? &f.code[static_cast<uint32_t>(s.add)] : nullptr,
                                   s.mul >= 0 ? &f.code[static_cast<uint32_t>(s.mul)] : nullptr};
        if (op[0] && op[1]) {
            if (op[1]->sf) return false; // the flags come from the add unit when it works
            if (op[0]->dst.k == Dst::K::kV && op[1]->dst.k == Dst::K::kV && loc[op[0]->dst.v].n == loc[op[1]->dst.v].n) return false;
        }
        int32_t ws = -1;
        for (int u = 0; u < 2; ++u) {
            if (!op[u]) continue;
            const Inst& i = *op[u];
            uint8_t w = wr::kNop, file = 0;
            if (i.dst.k == Dst::K::kV) {
                const Loc l = loc[i.dst.v];
                w = l.acc() ? static_cast<uint8_t>(wr::kR0 + l.n - Loc::kAcc) : static_cast<uint8_t>(l.n & 31);
                file = l.a() ? 1 : l.b() ? 2 : 0;
            } else if (i.dst.k == Dst::K::kPeri) {
                w = static_cast<uint8_t>(i.dst.v), file = i.dst.file;
            }
            if (file) {
                const int32_t want = (file == 2) != (u == 1); // unswapped, the add unit writes file A
                if (ws >= 0 && ws != want) return false;
                ws = want;
            }
            if (i.pack != Pack::kNone) {
                const bool color = i.unit == Unit::kMul && i.pack >= Pack::k8888 && i.pack <= Pack::k8d;
                if (!color && file != 1) return false;
                if (!p.mode(color) || in.pack != Pack::kNone) return false;
                in.pack = i.pack;
            }
            (u ? in.waddr_mul : in.waddr_add) = w;
            (u ? in.cond_mul : in.cond_add) = i.cond;
            in.sf |= i.sf;
            if (u) in.op_mul = i.unit == Unit::kMov ? MulOp::kV8min : i.unit == Unit::kSat8 ? (i.aop == AddOp::kV8adds ? MulOp::kV8adds : MulOp::kV8subs) : i.mop;
            else in.op_add = i.unit == Unit::kMov ? AddOp::kOr : i.aop;
            if (i.has_unif) {
                if (x.unif) return false;
                x.unif = true, x.u = i.u;
            }
            if (i.rot && !p.small(static_cast<uint8_t>(48 + i.rot))) return false;
        }
        in.ws = ws == 1;
        // operands with a choice of the port come last
        for (int late = 0; late < 2; ++late) {
            for (int u = 0; u < 2; ++u) {
                if (!op[u]) continue;
                const Inst& i = *op[u];
                const int n = num_src(i);
                for (int k = 0; k < n; ++k) {
                    if ((i.src[k].k == Opd::K::kUnif || i.src[k].k == Opd::K::kFifo) != (late == 1)) continue;
                    uint8_t& mux = u ? (k ? in.mul_b : in.mul_a) : (k ? in.add_b : in.add_a);
                    if (!p.take(i.src[k], loc, float_in(i), mux)) return false;
                }
                if (n == 1 && late == 1) (u ? in.mul_b : in.add_b) = u ? in.mul_a : in.add_a;
            }
        }
        if (op[1] && op[1]->rot && in.mul_a > qpu::kR3) return false;
        if (p.a >= 0) in.raddr_a = static_cast<uint8_t>(p.a);
        if (p.b >= 0) in.raddr_b = static_cast<uint8_t>(p.b);
        if (p.imm >= 0) in.raddr_b = static_cast<uint8_t>(p.imm), in.sig = Sig::kSmallImm;
        in.pm = p.pm == 1;
        in.unpack = in.pm ? p.r4_up : p.a_up;
        if (s.sig >= 0) {
            if (in.sig != Sig::kNone) return false;
            in.sig = f.code[static_cast<uint32_t>(s.sig)].sig;
        }
        uint64_t w;
        return qpu::peripherals(in) <= 1 && qpu::encode(in, w);
    }

    bool region(uint32_t a, uint32_t b);
    void thrsw(Sig sig, int32_t region_start);
    void finish(int32_t region_start);
    void reset(uint32_t block, const Inst& i);
    void branch(const Inst& i, int32_t region_start);
    bool run(Program& out);
};

bool Sched::region(uint32_t a, uint32_t b) {
    const uint32_t n = b - a;
    if (!n) return true;
    Vec<Edge> edges;
    struct Last {
        int32_t at = -1, lat = 1, weight = 1, readers = -1;
    } last[kResCount];
    Vec<uint32_t> readers;
    Vec<int32_t> next, earliest;
    if (!earliest.resize(n)) return oom = true, false;
    const int32_t base = size();
    auto floor = [&](uint32_t k, int32_t at) {
        if (earliest[k] < at - base) earliest[k] = at - base;
    };
    auto edge = [&](uint32_t from, uint32_t to, int32_t lat, int32_t weight) {
        if (from != to && !edges.push(Edge{from, to, lat, weight})) oom = true;
    };
    for (uint32_t k = 0; k < n; ++k) {
        const Acc ac = access(f.code[a + k]);
        for (uint32_t j = 0; j < ac.nr; ++j) {
            Last& l = last[ac.rd[j].r];
            if (l.at >= 0) edge(static_cast<uint32_t>(l.at), k, l.lat + ac.rd[j].extra, l.weight + ac.rd[j].extra);
            else floor(k, avail[ac.rd[j].r] + ac.rd[j].extra);
            if (!readers.push(k) || !next.push(l.readers)) return oom = true, false;
            l.readers = static_cast<int32_t>(readers.size() - 1);
        }
        for (uint32_t j = 0; j < ac.nw; ++j) {
            Last& l = last[ac.wr[j].r];
            const uint32_t r = ac.wr[j].r;
            const bool chain = r >= kResTmu;
            if (l.at >= 0) {
                const int32_t d = chain ? l.lat : l.lat - ac.wr[j].lat + 1;
                edge(static_cast<uint32_t>(l.at), k, d > 1 ? d : 1, chain ? l.weight : 1);
            } else {
                floor(k, chain ? avail[r] : avail[r] - ac.wr[j].lat + 1);
            }
            for (int32_t x = l.readers; x >= 0; x = next[static_cast<uint32_t>(x)])
                edge(readers[static_cast<uint32_t>(x)], k, r == kResFlags, r == kResFlags);
            l = Last{static_cast<int32_t>(k), ac.wr[j].lat, ac.wr[j].weight, -1};
        }
    }
    if (oom) return false;
    // Successors in one array, priorities from the longest path to the end of the region
    Vec<uint32_t> first, fill, npred;
    Vec<Edge> succ;
    Vec<int32_t> prio, time;
    if (!first.resize(n + 1) || !fill.resize(n) || !succ.resize(edges.size()) || !npred.resize(n) || !prio.resize(n) || !time.resize(n))
        return oom = true, false;
    for (const Edge& e : edges) ++first[e.from + 1], ++npred[e.to];
    for (uint32_t k = 0; k < n; ++k) first[k + 1] += first[k];
    for (const Edge& e : edges) succ[first[e.from] + fill[e.from]++] = e;
    for (uint32_t k = n; k-- > 0;) {
        int32_t p = 1;
        for (uint32_t e = first[k]; e < first[k + 1]; ++e)
            if (const int32_t q = prio[succ[e].to] + succ[e].weight; q > p) p = q;
        prio[k] = p, time[k] = -1;
        const Inst& i = f.code[a + k];
        if (i.has_unif) floor(k, unif_floor);
        const bool tlb = (i.kind == Inst::Kind::kSig && i.sig == Sig::kColorLoad) || (i.dst.k == Dst::K::kPeri && qpu::is_tlb(static_cast<uint8_t>(i.dst.v)));
        if (f.fs && tlb) floor(k, 2); // no scoreboard wait in the first two
    }
    Vec<uint32_t> ready;
    uint32_t done = 0;
    auto release = [&](uint32_t k, int32_t t) {
        for (uint32_t e = first[k]; e < first[k + 1]; ++e) {
            const Edge& s = succ[e];
            if (earliest[s.to] < t + s.lat) earliest[s.to] = t + s.lat;
            if (!--npred[s.to] && !ready.push(s.to)) oom = true;
        }
    };
    for (uint32_t k = 0; k < n; ++k)
        if (!npred[k] && !ready.push(k)) return oom = true, false;
    for (int32_t t = 0; done < n && !oom; ++t) {
        Slot s;
        Out x;
        for (;;) {
            int32_t best = -1;
            Slot bs;
            for (uint32_t r = 0; r < ready.size(); ++r) {
                const uint32_t k = ready[r];
                if (earliest[k] > t || (best >= 0 && prio[k] <= prio[ready[static_cast<uint32_t>(best)]])) continue;
                const Inst& i = f.code[a + k];
                const int32_t at = static_cast<int32_t>(a + k);
                Slot c = s;
                bool ok = false;
                if (self_move(i)) {
                    ok = true;
                } else if (i.kind == Inst::Kind::kSig) {
                    if (c.sig < 0) c.sig = at, ok = build(c, x);
                } else {
                    const bool both = i.unit == Unit::kMov || i.unit == Unit::kSat8;
                    const bool color = i.pack >= Pack::k8888 && i.pack <= Pack::k8d;
                    if (c.mul < 0 && (i.unit == Unit::kMul || (both && !color && !i.sf))) {
                        c.mul = at;
                        if (!(ok = build(c, x))) c.mul = s.mul;
                    }
                    if (!ok && c.add < 0 && i.unit != Unit::kMul) c.add = at, ok = build(c, x);
                }
                if (ok) best = static_cast<int32_t>(r), bs = c;
            }
            if (best < 0) break;
            const uint32_t k = ready[static_cast<uint32_t>(best)];
            s = bs, time[k] = self_move(f.code[a + k]) ? -1 : t;
            ready[static_cast<uint32_t>(best)] = ready.back();
            ready.pop();
            ++done;
            release(k, t);
        }
        if (s.empty()) {
            if (done == n) break;
            bool waiting = false;
            for (uint32_t k : ready) waiting |= earliest[k] > t;
            if (!waiting) return fail("instruction not encodable");
            nop();
            continue;
        }
        if (!build(s, x)) return fail("instruction not encodable");
        push(x);
    }
    for (uint32_t k = 0; k < n; ++k) {
        if (time[k] < 0) continue;
        const Acc ac = access(f.code[a + k]);
        for (uint32_t j = 0; j < ac.nw; ++j)
            if (const int32_t t = base + time[k] + ac.wr[j].lat; t > avail[ac.wr[j].r]) avail[ac.wr[j].r] = t;
    }
    return !oom;
}

// The switch happens after two more instructions: the signal goes back onto one of the last three of the region
void Sched::thrsw(Sig sig, int32_t region_start) {
    int32_t p = size();
    for (int32_t q = size() - 1; q >= region_start && q >= size() - 3; --q)
        if (o[static_cast<uint32_t>(q)].in.sig == Sig::kNone) p = q;
    if (p == size()) nop();
    if (oom) return;
    o[static_cast<uint32_t>(p)].in.sig = sig;
    while (!oom && size() < p + 3) nop();
}

void Sched::finish(int32_t region_start) {
    // Mesa vc4_qpu_emit.c ends no program on a tile buffer access, and HW-2806 wants distance to the Z write
    bool own = size() <= region_start;
    if (!own) {
        const Out& x = o[o.size() - 1];
        auto wr_ok = [](uint8_t w) { return w == wr::kNop || (w >= wr::kR0 && w <= wr::kR3); };
        auto rd_ok = [](uint8_t r) { return r == rd::kNop || (r < 32 && r != 14); };
        own = x.in.sig != Sig::kNone || !wr_ok(x.in.waddr_add) || !wr_ok(x.in.waddr_mul) || !rd_ok(x.in.raddr_a) || !rd_ok(x.in.raddr_b);
    }
    if (own) nop();
    if (oom) return;
    o[o.size() - 1].in.sig = Sig::kEnd;
    nop(), nop();
    if (!oom && f.fs) o[o.size() - 1].in.sig = Sig::kUnlockSb;
}

void Sched::reset(uint32_t block, const Inst& i) {
    Out l;
    l.in.sig = Sig::kLoadImm, l.in.cond_add = Cond::kAlways, l.in.waddr_add = wr::kR3;
    l.target = block, l.reset = true;
    push(l);
    Out x;
    x.in.op_add = AddOp::kAdd, x.in.cond_add = Cond::kAlways, x.in.waddr_add = wr::kUnifAddr, x.in.add_b = qpu::kR3;
    const Loc b = loc[i.src[0].v];
    if (b.a()) x.in.raddr_a = b.n, x.in.add_a = qpu::kMuxA;
    else if (b.b()) x.in.raddr_b = static_cast<uint8_t>(b.n - Loc::kB), x.in.add_a = qpu::kMuxB;
    else x.in.add_a = static_cast<uint8_t>(b.n - Loc::kAcc);
    push(x);
    unif_floor = size() + 2;
}

// Three instructions after a branch are executed on both ways: the last ones of the block go there unless they set flags
void Sched::branch(const Inst& i, int32_t region_start) {
    int32_t p = size();
    for (int32_t q = size() - 1; q >= region_start && q >= size() - 3; --q) {
        if (o[static_cast<uint32_t>(q)].in.sf) break;
        p = q;
    }
    Out x;
    x.in.sig = Sig::kBranch, x.in.br = i.bcond, x.target = i.target;
    nop();
    if (oom) return;
    for (int32_t k = size() - 1; k > p; --k) o[static_cast<uint32_t>(k)] = o[static_cast<uint32_t>(k - 1)];
    o[static_cast<uint32_t>(p)] = x;
    while (!oom && size() < p + 4) nop();
}

bool Sched::run(Program& out) {
    const uint32_t nb = f.blocks();
    Vec<uint32_t> pos, preds;
    Vec<uint8_t> known; // the stream position at the end of the block is the one of the layout
    if (!pos.resize(nb) || !preds.resize(nb) || !known.resize(nb)) return oom = true, false;
    auto falls = [&](uint32_t b) {
        const uint32_t e = f.block_end(b);
        if (e == f.block_start[b]) return true;
        const Inst& l = f.code[e - 1];
        return l.kind == Inst::Kind::kBranch ? l.bcond != qpu::BrCond::kAlways : !is_end(l);
    };
    for (uint32_t b = 0; b < nb; ++b) {
        const uint32_t e = f.block_end(b);
        if (b + 1 < nb && falls(b)) ++preds[b + 1];
        if (e > f.block_start[b] && f.code[e - 1].kind == Inst::Kind::kBranch) ++preds[f.code[e - 1].target];
    }
    bool ended = false;
    for (uint32_t b = 0; b < nb; ++b) {
        pos[b] = static_cast<uint32_t>(o.size());
        const uint32_t end = f.block_end(b);
        uint32_t i = f.block_start[b], body = end;
        const bool br = end > i && f.code[end - 1].kind == Inst::Kind::kBranch;
        if (br) --body;
        bool takes = false;
        for (uint32_t k = i; k < end; ++k) takes |= f.code[k].has_unif;
        const bool follows = !b || (preds[b] == 1 && falls(b - 1) && known[b - 1]);
        known[b] = follows || takes;
        if (i < body && f.code[i].kind == Inst::Kind::kReset) {
            if (!follows && takes) reset(b, f.code[i]);
            ++i;
        } else if (!follows && takes) {
            return fail("uniforms after a branch without a stream reset");
        }
        int32_t start = size();
        for (;;) {
            uint32_t j = i;
            while (j < body && !is_switch(f.code[j]) && !is_end(f.code[j])) ++j;
            start = size();
            if (!region(i, j)) return false;
            if (j == body) break;
            if (is_end(f.code[j])) {
                finish(start);
                ended = true;
            } else {
                thrsw(f.code[j].sig, start);
            }
            i = j + 1;
        }
        if (br) branch(f.code[end - 1], start);
        // everything is settled for the next block, where a rotation may be the first reader of an accumulator
        int32_t land = 0;
        for (uint32_t r = 0; r < kResCount && !ended; ++r)
            if (const int32_t t = avail[r] + (r >= Loc::kAcc && r < kResR4); t > land) land = t;
        while (!oom && size() < land) nop();
    }
    if (oom) return false;
    if (!ended) return fail("program has no end");
    Vec<uint32_t> upos;
    if (!upos.resize(nb)) return oom = true, false;
    uint32_t taken = 0, b = 0;
    for (uint32_t i = 0; i < o.size(); ++i) {
        while (b < nb && pos[b] == i) upos[b++] = taken;
        taken += o[i].unif;
    }
    while (b < nb) upos[b++] = taken;
    for (uint32_t i = 0; i < o.size(); ++i) {
        Out& x = o[i];
        if (x.reset) x.in.imm = upos[x.target] * 4;
        else if (x.in.sig == Sig::kBranch) x.in.imm = (pos[x.target] - (i + 4)) * 8;
        uint64_t w;
        if (!qpu::encode(x.in, w)) return fail("encode failed");
        if (!out.code.push(w) || (x.unif && !out.uniforms.push(x.u))) return oom = true, false;
    }
    return true;
}

// Moves an operand through the scratch accumulator when both need one read port
bool legalize(Func& f, Vec<Loc>& loc, bool threaded) {
    Vec<Inst> code;
    Vec<uint32_t> start;
    const uint32_t scratch = static_cast<uint32_t>(f.vregs.size());
    if (!f.vregs.push(VregInfo{}) || !loc.push(Loc{Loc::kScratch})) return false;
    uint32_t b = 0;
    for (uint32_t k = 0; k <= f.code.size(); ++k) {
        while (b < f.blocks() && f.block_start[b] == k) {
            if (!start.push(static_cast<uint32_t>(code.size()))) return false;
            ++b;
        }
        if (k == f.code.size()) break;
        Inst x = f.code[k];
        if (!threaded && is_switch(x)) continue;
        if (x.kind == Inst::Kind::kAlu && num_src(x) == 2) {
            Opd &p = x.src[0], &q = x.src[1];
            auto port = [&](const Opd& s) { // 1 file A, 2 file B or the immediate
                if (s.k == Opd::K::kV) return loc[s.v].a() ? 1 : loc[s.v].b() ? 2 : 0;
                if (s.k == Opd::K::kPeri) return s.b ? 2 : 1;
                return s.k == Opd::K::kImm ? 2 : 0;
            };
            auto addr = [&](const Opd& s) { return s.k == Opd::K::kV ? loc[s.v].n & 31u : s.v; };
            const bool same = p.k == q.k && addr(p) == addr(q) && p.up == q.up;
            const bool flexible = p.k == Opd::K::kUnif || p.k == Opd::K::kFifo || q.k == Opd::K::kUnif || q.k == Opd::K::kFifo;
            const bool ports = port(p) && port(p) == port(q) && !same;
            const bool modes = (p.k == Opd::K::kR4) != (q.k == Opd::K::kR4) && p.up != Unpack::kNone && q.up != Unpack::kNone;
            const bool twice = p.k == Opd::K::kR4 && q.k == Opd::K::kR4 && !same;
            if (!flexible && (ports || modes || twice)) {
                Opd& s = p.k == Opd::K::kImm ? q : p;
                Inst m;
                m.src[0] = s, m.dst = dvreg(scratch);
                m.unit = Unit::kMov;
                if (s.up != Unpack::kNone && float_in(x)) m.unit = Unit::kAdd, m.aop = AddOp::kFmax, m.src[1] = s;
                if (!code.push(m)) return false;
                s = vreg(scratch);
            }
        }
        if (!code.push(x)) return false;
    }
    f.code = static_cast<Vec<Inst>&&>(code);
    f.block_start = static_cast<Vec<uint32_t>&&>(start);
    return true;
}

} // namespace

bool schedule(Func& f, Vec<Loc>& loc, bool threaded, Program& out, const char** why) {
    *why = "out of memory";
    if (!legalize(f, loc, threaded)) return false;
    Sched s(f, loc, threaded);
    out.code.clear(), out.uniforms.clear();
    if (s.run(out)) return true;
    if (s.why) *why = s.why;
    return false;
}

} // namespace fb::vc4::cg
