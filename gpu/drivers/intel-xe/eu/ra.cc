// Intel EU register allocation: per GRF liveness, interference graph, Chaitin-Briggs colouring with sized registers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/intel-xe/eu/live.h"

namespace fb::xe::eu::cg {
namespace {

constexpr const char kNoMem[] = "out of memory";

// Node pairs, made sorted and unique from time to time so that repeated conflicts do not grow the list.
struct Edges {
    size_t nodes; // number of them
    Vec<uint64_t> e, tmp;
    Vec<uint32_t> at;
    size_t limit = 1u << 16;
    bool failed = false;

    // Stable counting sort by the node in the bits from shift on
    void sort(const Vec<uint64_t>& from, Vec<uint64_t>& to, uint32_t shift) {
        for (uint32_t& c : at) c = 0;
        for (const uint64_t x : from) ++at[static_cast<uint32_t>(x >> shift) + 1];
        for (size_t k = 0; k < nodes; ++k) at[k + 1] += at[k];
        for (const uint64_t x : from) to[at[static_cast<uint32_t>(x >> shift)]++] = x;
    }
    void unique() {
        if (e.failed() || !tmp.resize(e.size()) || !at.resize(nodes + 1)) return (void)(failed = true);
        sort(e, tmp, 0), sort(tmp, e, 32);
        size_t n = 0;
        for (size_t k = 0; k < e.size(); ++k)
            if (!n || e[n - 1] != e[k]) e[n++] = e[k];
        e.resize(n);
    }
    void add(uint32_t a, uint32_t b) {
        e.push(uint64_t{a} << 32 | b);
        e.push(uint64_t{b} << 32 | a);
        if (e.size() < limit || failed) return;
        unique();
        if (e.size() > limit / 2) limit = e.size() * 2;
    }
};

// Sparse set of live units: visiting costs what is live, not the size of the program.
struct LiveSet {
    Vec<uint32_t> list, pos;
    bool init(size_t n) { return pos.resize(n) && list.reserve(n); }
    void load(const uint32_t* bits, size_t words) {
        list.clear();
        for_bits(bits, words, [&](uint32_t u) { add(u); });
    }
    bool has(uint32_t u) const { return pos[u] < list.size() && list[pos[u]] == u; }
    void add(uint32_t u) {
        if (has(u)) return;
        pos[u] = static_cast<uint32_t>(list.size());
        list.push(u);
    }
    void remove(uint32_t u) {
        if (!has(u)) return;
        const uint32_t l = list.back();
        list[pos[u]] = l, pos[l] = pos[u];
        list.pop();
    }
};

// Bytes from one channel to the next
uint32_t pitch(const Reg& r) { return type_size(r.type) * r.hstride; }

// A wide instruction runs as two halves: the first half's result must not land on operands of the second.
bool halves_overlap(const VInst& v, uint32_t s, const Nodes& N) {
    if (is_send(v.i.op)) return true;
    const Reg& r = v.i.src[s];
    return v.vs[s] == kNoV || N.size_of(v.vs[s]) != 2 || N.size_of(v.vd) != 2 || r.vstride != r.width * r.hstride ||
           type_size(r.type) < 4 || pitch(r) * v.i.exec != 64 || pitch(v.i.dst) != pitch(r);
}

// Where the channels of a value are: 0 for a dword each, h + 1 for 8 bytes each from channel 8 * h on
uint8_t lanes(const Inst& i) {
    const bool wide = !i.nomask && !is_send(i.op) && i.exec >= 4 && type_size(i.dst.type) >= 4 && pitch(i.dst) == 8;
    return wide ? static_cast<uint8_t>(i.group / 8 + 1) : 0;
}

// Blocks between the first and last one touching a node, whole loops included where it crosses their bounds. Channels
// that wait at a join or left a loop keep their values there, which only writes without an execution mask reach.
struct Spans {
    Vec<uint32_t> lo, hi;
    Vec<uint32_t> head, next; // per block, the nodes that start in it and reach another one
    Vec<uint32_t> over;       // nodes across the current block
    bool init(const Vec<VInst>& code, const Nodes& N, const Liveness& L) {
        const size_t n = N.base.size();
        if (!lo.resize(n) || !hi.resize(n)) return false;
        for (uint32_t& x : lo) x = kNoV;
        auto touch = [&](uint32_t v, uint32_t b) {
            if (lo[v] == kNoV || b < lo[v]) lo[v] = b;
            if (b > hi[v]) hi[v] = b;
        };
        Vec<uint32_t> loops;
        Vec<uint64_t> done; // inner loops first
        for (uint32_t b = 0; b < L.bl.size(); ++b) {
            for_bits(L.in.row(b), L.in.words, [&](uint32_t u) { touch(N.node_of[u], b); });
            for_bits(L.out.row(b), L.out.words, [&](uint32_t u) { touch(N.node_of[u], b); });
            for (uint32_t ip = L.bl[b].start; ip <= L.bl[b].end; ++ip) {
                auto at = [&](uint32_t u) { touch(N.node_of[u], b); };
                N.uses(code[ip], at), N.defs(code[ip], at);
                if (code[ip].i.op == Op::kDo) loops.push(b);
                if (code[ip].i.op == Op::kWhile && !loops.empty()) done.push(uint64_t{loops.back()} << 32 | b), loops.pop();
            }
        }
        for (const uint64_t l : done) {
            const uint32_t s = static_cast<uint32_t>(l >> 32), e = static_cast<uint32_t>(l);
            for (size_t v = 0; v < n; ++v) {
                if (lo[v] == kNoV || hi[v] < s || lo[v] > e || (lo[v] >= s && hi[v] <= e)) continue;
                lo[v] = lo[v] < s ? lo[v] : s, hi[v] = hi[v] > e ? hi[v] : e;
            }
        }
        if (!head.resize(L.bl.size()) || !next.resize(n) || !over.reserve(n)) return false;
        for (uint32_t& x : head) x = kNoV;
        for (uint32_t v = static_cast<uint32_t>(n); v-- > 0;)
            if (lo[v] < hi[v]) next[v] = head[lo[v]], head[lo[v]] = v;
        return !loops.failed() && !done.failed();
    }
    // Moves on to block b; blocks are entered in order.
    void enter(uint32_t b) {
        size_t k = 0;
        for (const uint32_t v : over)
            if (hi[v] >= b) over[k++] = v;
        over.resize(k);
        for (uint32_t v = head[b]; v != kNoV; v = next[v]) over.push(v);
    }
};

// Waiting registers, the cheapest to spill for the room it frees first. Loads only fall, so an entry with an old load
// is never too far back and is put in place when it comes up.
struct Blocked {
    struct Entry {
        uint32_t cost, load, v;
        bool before(const Entry& o) const {
            const uint64_t a = uint64_t{cost} * o.load, b = uint64_t{o.cost} * load;
            return a != b ? a < b : v < o.v;
        }
    };
    Vec<Entry> heap;

    void down(size_t k) {
        for (const size_t n = heap.size();;) {
            size_t least = k;
            for (size_t c = 2 * k + 1; c <= 2 * k + 2 && c < n; ++c)
                if (heap[c].before(heap[least])) least = c;
            if (least == k) return;
            const Entry t = heap[k];
            heap[k] = heap[least], heap[least] = t, k = least;
        }
    }
    void order() {
        for (size_t k = heap.size() / 2; k-- > 0;) down(k);
    }
    uint32_t pop(const Vec<uint32_t>& load, const Vec<uint8_t>& state) {
        while (!heap.empty()) {
            Entry& top = heap[0];
            const uint32_t v = top.v;
            if (!state[v] && top.load == load[v]) return v;
            if (state[v]) top = heap.back(), heap.pop();
            else top.load = load[v];
            down(0);
        }
        return kNoV;
    }
};

// Adjacency in CSR form plus the colouring state. Message registers only neighbour each other.
struct Graph {
    const Nodes& N;
    Vec<uint32_t> off, adj, cost, color;

    static uint32_t align(uint32_t size) { return size == 2 ? 2 : 1; }
    // Start positions of a register of size s that one of size t can block
    static uint32_t blocks(uint32_t s, uint32_t t) {
        const uint32_t a = align(s);
        return s == t && a == s ? 1 : (s + t - 1 + a - 1) / a;
    }

    bool build(Edges& E) {
        E.unique();
        if (E.failed) return false;
        const size_t n = N.base.size();
        if (!off.resize(n + 1) || !adj.reserve(E.e.size()) || !color.resize(n)) return false;
        for (const uint64_t e : E.e) {
            adj.push(static_cast<uint32_t>(e));
            ++off[(e >> 32) + 1];
        }
        for (size_t v = 0; v < n; ++v) off[v + 1] += off[v];
        E.e.reset(), E.tmp.reset();
        return !adj.failed();
    }

    // Where messages go: anywhere that suits them, or (pin) at fixed registers that leave the rest to values
    struct Places {
        uint32_t hi; // values use [kFirstGrf, hi)
        bool pin = false;
        uint32_t payload = 0, response = 0;
    };
    uint32_t first(uint32_t v) const { return N.in_mrf(v) ? 1 : N.regs[v].kind == RegKind::kLastPayload ? 112 : kFirstGrf; }
    uint32_t end(uint32_t v, const Places& at) const { // r127 is not allowed as a message destination
        const RegKind k = N.regs[v].kind;
        return N.in_mrf(v) ? N.mrfs : k == RegKind::kValue ? at.hi : k == RegKind::kResponse ? kGrfs - 1 : kGrfs;
    }

    // Colours all virtual registers; those without a free place are listed in failed.
    const char* run(const Places& at, Vec<uint32_t>& failed) {
        const uint32_t nv = N.nv, none = kNoV;
        auto fixed = [&](uint32_t v) { return v >= nv || (at.pin && N.regs[v].kind != RegKind::kValue); };
        auto places = [&](uint32_t v) {
            const uint32_t s = N.size_of(v), lo = first(v), hi = end(v, at);
            return hi < lo + s ? 0 : (hi - lo - s) / align(s) + 1;
        };
        for (uint32_t v = 0; v < color.size(); ++v)
            color[v] = v >= nv ? v - nv : !fixed(v) ? none : N.regs[v].kind == RegKind::kResponse ? at.response : at.payload;
        Vec<uint32_t> load, stack, low;
        Vec<uint8_t> state; // 0 waiting, 1 queued as colourable, 2 on the stack
        if (!load.resize(nv) || !state.resize(nv) || !stack.reserve(nv) || !low.reserve(nv)) return kNoMem;
        uint32_t left = nv;
        for (uint32_t v = 0; v < nv; ++v) {
            if (fixed(v)) {
                for (uint32_t a = off[v]; a < off[v + 1]; ++a)
                    if (fixed(adj[a]) && color[adj[a]] < color[v] + N.size_of(v) && color[v] < color[adj[a]] + N.size_of(adj[a]))
                        return "message registers overlap";
                state[v] = 2, --left;
                continue;
            }
            for (uint32_t a = off[v]; a < off[v + 1]; ++a) load[v] += blocks(N.size_of(v), N.size_of(adj[a]));
            state[v] = load[v] < places(v);
        }
        Blocked blocked;
        for (uint32_t v = nv; v-- > 0;) {
            if (state[v] == 1) low.push(v);
            else if (!state[v] && !blocked.heap.push({cost[v], load[v], v})) return kNoMem;
        }
        blocked.order();
        for (; left; --left) {
            uint32_t pick = none;
            if (!low.empty()) {
                pick = low.back(), low.pop();
            } else { // coloured if possible, else spilled
                pick = blocked.pop(load, state);
            }
            state[pick] = 2;
            stack.push(pick);
            for (uint32_t a = off[pick]; a < off[pick + 1]; ++a) {
                const uint32_t w = adj[a];
                if (w >= nv || state[w] == 2) continue;
                load[w] -= blocks(N.size_of(w), N.size_of(pick));
                if (!state[w] && load[w] < places(w)) state[w] = 1, low.push(w);
            }
        }
        Vec<uint32_t> used;
        if (!used.resize((kGrfs + 31) / 32)) return kNoMem;
        for (size_t s = stack.size(); s-- > 0;) {
            const uint32_t v = stack[s], sz = N.size_of(v), hi = end(v, at);
            for (uint32_t& w : used) w = 0;
            for (uint32_t a = off[v]; a < off[v + 1]; ++a)
                if (color[adj[a]] != none)
                    for (uint32_t k = 0; k < N.size_of(adj[a]); ++k) bset(used.data(), color[adj[a]] + k);
            uint32_t r = first(v);
            for (; r + sz <= hi; r += align(sz)) {
                bool free = true;
                for (uint32_t k = 0; k < sz; ++k) free &= !bget(used.data(), r + k);
                if (free) break;
            }
            if (r + sz <= hi) color[v] = r;
            else failed.push(v);
        }
        return failed.failed() ? kNoMem : nullptr;
    }
};

} // namespace

// Channels a predicate leaves out of a message response are never used.
bool def_reads(const VInst& v) { return v.partial || (v.i.pred && v.i.op != Op::kSel && !is_send(v.i.op)); }

const char* liveness(const Vec<VInst>& code, const Nodes& N, Liveness& L) {
    if (const char* e = blocks_of(code, L.bl, L.edges, L.block_of)) return e;
    const size_t nb = L.bl.size(), nu = N.units;
    Sets use, def;
    if (!use.init(nb, nu) || !def.init(nb, nu) || !L.in.init(nb, nu) || !L.out.init(nb, nu)) return "out of memory";
    for (size_t b = 0; b < nb; ++b) {
        uint32_t *u = use.row(b), *d = def.row(b);
        for (uint32_t ip = L.bl[b].start; ip <= L.bl[b].end; ++ip) {
            N.uses(code[ip], [&](uint32_t x) {
                if (!bget(d, x)) bset(u, x);
            });
            N.defs(code[ip], [&](uint32_t x) { bset(d, x); });
        }
    }
    // Edges into each block; a block is looked at again when what it passes values to has changed
    Vec<uint32_t> head, next;
    Vec<uint8_t> todo;
    if (!head.resize(nb) || !next.resize(L.edges.size()) || !todo.resize(nb)) return "out of memory";
    for (size_t b = 0; b < nb; ++b) head[b] = kNoV, todo[b] = 1;
    for (uint32_t e = 0; e < L.edges.size(); ++e) next[e] = head[L.edges[e].to], head[L.edges[e].to] = e;
    const size_t W = use.words;
    for (bool again = true; again;) {
        again = false;
        for (size_t b = nb; b-- > 0;) {
            if (!todo[b]) continue;
            todo[b] = 0;
            uint32_t* in = L.in.row(b);
            const uint32_t *u = use.row(b), *d = def.row(b), *o = L.out.row(b);
            bool changed = false;
            for (size_t w = 0; w < W; ++w) {
                const uint32_t x = u[w] | (o[w] & ~d[w]);
                changed |= x != in[w];
                in[w] = x;
            }
            for (uint32_t e = changed ? head[b] : kNoV; e != kNoV; e = next[e]) {
                const uint32_t from = L.edges[e].from;
                uint32_t* to = L.out.row(from);
                for (size_t w = 0; w < W; ++w) to[w] |= in[w];
                todo[from] = 1, again |= from >= b;
            }
        }
    }
    return nullptr;
}

const char* blocks_of(const Vec<VInst>& code, Vec<CfgBlock>& bl, Vec<CfgEdge>& edges, Vec<uint32_t>& block_of) {
    Vec<Inst> ops;
    if (!ops.resize(code.size())) return "out of memory";
    for (size_t k = 0; k < code.size(); ++k) ops[k].op = code[k].i.op, ops[k].pred = code[k].i.pred;
    return build_cfg(ops, bl, edges, block_of);
}

const char* allocate(Vec<VInst>& code, const Vec<VReg>& regs, uint32_t payload, uint32_t hi, bool spill, uint32_t& scratch,
                     uint32_t& spilled, const Gen& g) {
    spilled = 0;
    if (regs.empty()) return nullptr;
    if (code.empty() || regs.failed()) return "out of memory";
    Nodes N{regs, payload, g.mrfs, {}, {}};
    Liveness L;
    if (!N.init()) return "out of memory";
    if (const char* e = liveness(code, N, L)) return e;

    // Registers read before any write (IR temps start at 0) are zeroed at entry.
    uint32_t undef = 0;
    for_bits(L.in.row(0), L.in.words, [&](uint32_t u) { undef += N.node_of[u] < N.nv; });
    if (undef) {
        Vec<VInst> c;
        if (!c.reserve(code.size() + undef)) return "out of memory";
        for_bits(L.in.row(0), L.in.words, [&](uint32_t u) {
            const uint32_t v = N.node_of[u];
            if (v >= N.nv) return;
            VInst z;
            z.i.op = Op::kMov, z.i.nomask = true, z.vd = v;
            z.i.dst = grf(u - N.base[v], Type::kUD), z.i.src[0] = imm_ud(0);
            c.push(z);
        });
        for (const VInst& v : code) c.push(v);
        if (c.failed()) return "out of memory";
        code = static_cast<Vec<VInst>&&>(c);
        L = Liveness{};
        if (const char* e = liveness(code, N, L)) return e;
    }

    // Interference: a def conflicts with everything live after it. Spill costs weigh loops.
    Graph G{N, {}, {}, {}, {}};
    Edges E{N.base.size(), {}, {}, {}};
    LiveSet live;
    if (!live.init(N.units) || !G.cost.resize(N.nv)) return "out of memory";
    Spans span;
    if (!span.init(code, N, L)) return kNoMem;
    bool wide = false, packed = false;
    constexpr uint8_t kMixed = 0xff; // written with different lanes()
    Vec<uint8_t> place, written;     // lanes() of each register, which have one
    if (!place.resize(N.base.size()) || !written.resize(N.base.size())) return kNoMem;
    for (const VInst& v : code) {
        if (v.vd == kNoV || v.i.nomask) continue;
        const uint8_t at = lanes(v.i);
        place[v.vd] = written[v.vd] && place[v.vd] != at ? kMixed : at;
        written[v.vd] = 1, packed |= at != 0;
    }
    for (const VReg& r : regs) wide |= r.kind == RegKind::kValue && r.size > 1;
    auto message = [&](uint32_t x) { return x < N.nv && regs[x].kind != RegKind::kValue; };
    auto apart = [&](uint32_t x, uint32_t y) { return place[x] != place[y] || place[x] == kMixed; };
    uint32_t weight = 1;
    for (const VInst& v : code) {
        if (v.i.op == Op::kDo && weight < 1u << 15) weight <<= 3;
        if (v.i.op == Op::kWhile && weight > 1) weight >>= 3;
        for (uint32_t s = 0; s < 3; ++s)
            if (v.vs[s] != kNoV) G.cost[v.vs[s]] += weight;
        if (v.vd != kNoV) G.cost[v.vd] += weight;
    }
    for (size_t b = 0; b < L.bl.size(); ++b) {
        live.load(L.out.row(b), L.out.words);
        span.enter(static_cast<uint32_t>(b));
        for (uint32_t ip = L.bl[b].end + 1; ip-- > L.bl[b].start;) {
            const VInst& v = code[ip];
            uint32_t first, n;
            if (v.vd != kNoV && dst_grfs(v.i, first, n)) {
                uint32_t last = kNoV;
                auto conflict = [&](uint32_t u) {
                    const uint32_t x = N.node_of[u];
                    if (x != v.vd && x != last && N.in_mrf(x) == N.in_mrf(v.vd)) E.add(v.vd, x);
                    last = x;
                };
                for (const uint32_t u : live.list) conflict(u);
                // NoMask writes reach the disabled channels of values that span this block, and so do 16 channel messages:
                // their channels are not where a value in the same registers has them. The same holds for doubles and dwords.
                if (v.i.nomask || wide || packed)
                    for (const uint32_t x : span.over)
                        if (x != v.vd && N.in_mrf(x) == N.in_mrf(v.vd) &&
                            (v.i.nomask || (wide && (message(v.vd) || message(x))) || apart(v.vd, x))) E.add(v.vd, x);
                if (v.i.exec > 8 || is_send(v.i.op) || pitch(v.i.dst) * v.i.exec > 32)
                    for (uint32_t s = 0; s < 3; ++s)
                        if (halves_overlap(v, s, N)) N.src(v, s, conflict);
                if (!def_reads(v)) N.defs(v, [&](uint32_t u) { live.remove(u); });
            }
            N.uses(v, [&](uint32_t u) { live.add(u); });
        }
    }
    if (E.e.failed() || !G.build(E)) return "out of memory";

    uint32_t unit = 1, pay = 0, resp = 0;
    for (uint32_t v = 0; v < N.nv; ++v) {
        uint32_t& m = regs[v].kind == RegKind::kValue ? unit : regs[v].kind == RegKind::kResponse ? resp : pay;
        m = regs[v].size > m ? regs[v].size : m;
        if (regs[v].kind != RegKind::kValue) G.cost[v] = 1u << 24; // coloured early
    }
    Vec<uint32_t> failed;
    if (const char* e = G.run({hi}, failed)) return e;
    if (!failed.empty() && !spill) return kPressure;
    if (!failed.empty()) { // again, with fixed message registers and some for the values in scratch memory
        if (g.mrfs) pay = 0;
        Graph::Places at{0, true, g.mrfs ? 1 : kGrfs - 1 - pay, kGrfs - 1 - pay - resp};
        Spill sp;
        sp.unit = unit, sp.first = (at.response - Spill::regs(unit, g)) & ~1u;
        sp.base = (scratch + g.grf_bytes - 1) & ~(g.grf_bytes - 1);
        if (sp.first < payload) return kNoRoom;
        for (uint32_t v = 0; v < N.nv; ++v)
            if (N.in_mrf(v) && regs[v].size > g.mrfs - 1 - Spill::kMrfs) return "message leaves no room to spill";
        at.hi = hi < sp.first ? hi : sp.first;
        if (!sp.slot.resize(N.nv)) return kNoMem;
        for (uint32_t& x : sp.slot) x = kNoV;
        failed.clear();
        if (const char* e = G.run(at, failed)) return e;
        for (const uint32_t v : failed) sp.slot[v] = sp.bytes, sp.bytes += regs[v].size * g.grf_bytes;
        if (sp.base + sp.bytes > kMaxScratch) return "spilled registers exceed the scratch space";
        spilled = static_cast<uint32_t>(failed.size());
        scratch = sp.base + sp.bytes;
        if (const char* e = insert_spills(code, regs, sp, g)) return e;
    }
    for (VInst& v : code) {
        auto place = [&](uint32_t x, Reg& r) {
            if (x == kNoV) return;
            r.nr = static_cast<uint8_t>(r.nr + G.color[x]);
            if (N.in_mrf(x)) r.file = File::kMrf;
        };
        place(v.vd, v.i.dst);
        for (uint32_t s = 0; s < 3; ++s) place(v.vs[s], v.i.src[s]);
    }
    return nullptr;
}

} // namespace fb::xe::eu::cg
