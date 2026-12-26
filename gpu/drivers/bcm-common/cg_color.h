// Broadcom shader compilers: liveness and graph colouring over the low-level IR of each QPU generation
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include <stdint.h>

#include "core/vec.h"

// Func has code, vregs, block_start, blocks() and block_end(). Its namespace provides for its instructions:
//   each_use(i, fn), each_def(i, fn): fn(vreg) for what i reads (a kept old value too) and writes
//   kills(i): the writes of i replace the whole old value
//   falls_through(f, b): block b can reach block b + 1
//   branch_target(i): the block i branches to, kNoTarget if it does not
namespace fb::bcm::cg {

using gpu::Vec;

inline constexpr uint32_t kNoTarget = ~0u;

struct Bits {
    Vec<uint64_t> w;
    uint32_t words = 0;
    bool init(uint32_t sets, uint32_t n) {
        words = (n + 63) / 64;
        return w.resize(size_t(sets) * words);
    }
    uint64_t* set(uint32_t i) { return w.data() + size_t(i) * words; }
};

inline bool test(const uint64_t* s, uint32_t v) { return s[v >> 6] >> (v & 63) & 1; }
inline void add(uint64_t* s, uint32_t v) { s[v >> 6] |= 1ull << (v & 63); }
inline void del(uint64_t* s, uint32_t v) { s[v >> 6] &= ~(1ull << (v & 63)); }
template <class Fn> void each_bit(const uint64_t* s, uint32_t words, Fn fn) {
    for (uint32_t k = 0; k < words; ++k)
        for (uint64_t m = s[k]; m; m &= m - 1) fn(k * 64 + static_cast<uint32_t>(__builtin_ctzll(m)));
}

// Heap sort: no recursion, no allocation
template <class T> void sort(T* p, size_t n) {
    auto sift = [&](size_t i, size_t e) {
        for (;;) {
            size_t c = 2 * i + 1;
            if (c >= e) return;
            if (c + 1 < e && p[c] < p[c + 1]) ++c;
            if (!(p[i] < p[c])) return;
            T t = p[i];
            p[i] = p[c], p[c] = t, i = c;
        }
    };
    for (size_t i = n / 2; i-- > 0;) sift(i, n);
    for (size_t e = n; e > 1; --e) {
        T t = p[0];
        p[0] = p[e - 1], p[e - 1] = t;
        sift(0, e - 1);
    }
}

// Live-in and live-out sets of every block
struct Live {
    Bits in, out;
    template <class Func> bool run(const Func& f) {
        const uint32_t nb = f.blocks(), nv = static_cast<uint32_t>(f.vregs.size());
        Bits use, def;
        if (!in.init(nb, nv) || !out.init(nb, nv) || !use.init(nb, nv) || !def.init(nb, nv)) return false;
        for (uint32_t b = 0; b < nb; ++b) {
            uint64_t* u = use.set(b);
            uint64_t* d = def.set(b);
            for (uint32_t i = f.block_start[b]; i < f.block_end(b); ++i) {
                const auto& x = f.code[i];
                each_use(x, [&](uint32_t v) {
                    if (!test(d, v)) add(u, v);
                });
                if (kills(x)) each_def(x, [&](uint32_t v) { add(d, v); });
            }
        }
        for (bool changed = true; changed;) {
            changed = false;
            for (uint32_t b = nb; b-- > 0;) {
                uint64_t* o = out.set(b);
                auto merge = [&](uint32_t s) {
                    const uint64_t* si = in.set(s);
                    for (uint32_t k = 0; k < in.words; ++k) o[k] |= si[k];
                };
                if (falls_through(f, b) && b + 1 < nb) merge(b + 1);
                const uint32_t e = f.block_end(b);
                if (e > f.block_start[b])
                    if (const uint32_t t = branch_target(f.code[e - 1]); t != kNoTarget) merge(t);
                uint64_t* ii = in.set(b);
                const uint64_t* u = use.set(b);
                const uint64_t* d = def.set(b);
                for (uint32_t k = 0; k < in.words; ++k) {
                    const uint64_t n = u[k] | (o[k] & ~d[k]);
                    if (n != ii[k]) ii[k] = n, changed = true;
                }
            }
        }
        return true;
    }
};

// Interference graph
class Graph {
public:
    // visit(i, live) sees every instruction with the set live after it, from the end of each block to its start
    template <class Func, class Visit> bool build(const Func& f, Visit visit) {
        nv_ = static_cast<uint32_t>(f.vregs.size());
        Live live;
        Vec<uint64_t> cur, edges;
        if (!live.run(f) || !seen_.resize(nv_) || !cur.resize(live.in.words)) return false;
        for (uint32_t b = 0; b < f.blocks(); ++b) {
            for (uint32_t k = 0; k < live.in.words; ++k) cur[k] = live.out.set(b)[k];
            for (uint32_t i = f.block_end(b); i-- > f.block_start[b];) {
                const auto& x = f.code[i];
                visit(x, cur.data(), live.in.words);
                each_def(x, [&](uint32_t d) {
                    seen_[d] = 1;
                    each_bit(cur.data(), live.in.words, [&](uint32_t o) {
                        if (o != d) (void)edges.push(uint64_t(o < d ? o : d) << 32 | (o < d ? d : o));
                    });
                    if (kills(x)) del(cur.data(), d);
                });
                each_use(x, [&](uint32_t u) {
                    seen_[u] = 1;
                    add(cur.data(), u);
                });
            }
        }
        if (edges.failed()) return false;
        sort(edges.data(), edges.size());
        uint32_t ne = 0;
        for (uint32_t i = 0; i < edges.size(); ++i)
            if (!ne || edges[i] != edges[ne - 1]) edges[ne++] = edges[i];
        Vec<uint32_t> fill;
        if (!start_.resize(nv_ + 1) || !adj_.resize(size_t(ne) * 2) || !fill.resize(nv_)) return false;
        for (uint32_t i = 0; i < ne; ++i) ++start_[uint32_t(edges[i] >> 32) + 1], ++start_[uint32_t(edges[i]) + 1];
        for (uint32_t v = 0; v < nv_; ++v) start_[v + 1] += start_[v];
        for (uint32_t i = 0; i < ne; ++i) {
            const uint32_t a = uint32_t(edges[i] >> 32), c = uint32_t(edges[i]);
            adj_[start_[a] + fill[a]++] = c;
            adj_[start_[c] + fill[c]++] = a;
        }
        return true;
    }

    // Chaitin-Briggs simplification with optimistic colouring, no spilling. K(v): registers v may take, fixed(v): v has
    // its register already; pick(v) chooses one after all that were simplified later, false if none is left
    template <class K, class Fixed, class Pick> bool color(K k, Fixed fixed, Pick pick, bool& oom) const {
        oom = true;
        Vec<uint8_t> removed;
        Vec<uint32_t> stack, work, deg;
        if (!removed.resize(nv_) || !deg.resize(nv_)) return false;
        uint32_t left = 0;
        for (uint32_t v = 0; v < nv_; ++v) {
            if (!seen_[v] || fixed(v)) removed[v] = 1;
            else ++left;
        }
        // degrees count only the neighbours still in the graph; fixed ones stay
        for (uint32_t v = 0; v < nv_; ++v) {
            if (removed[v]) continue;
            each(v, [&](uint32_t n) { deg[v] += !removed[n] || fixed(n); });
            if (deg[v] < k(v) && !work.push(v)) return false;
        }
        while (left) {
            uint32_t v = ~0u;
            while (!work.empty() && v == ~0u) {
                if (!removed[work.back()]) v = work.back();
                work.pop();
            }
            if (v == ~0u) { // none is trivial: the one with the most neighbours
                uint32_t best = 0;
                for (uint32_t w = 0; w < nv_; ++w)
                    if (!removed[w] && (v == ~0u || deg[w] > best)) v = w, best = deg[w];
            }
            removed[v] = 1, --left;
            if (!stack.push(v)) return false;
            bool ok = true;
            each(v, [&](uint32_t n) {
                if (!removed[n] && deg[n]-- == k(n)) ok &= work.push(n);
            });
            if (!ok) return false;
        }
        oom = false;
        for (; !stack.empty(); stack.pop())
            if (!pick(stack.back())) return false;
        return true;
    }
    template <class Fn> void each(uint32_t v, Fn fn) const {
        for (uint32_t e = start_[v]; e < start_[v + 1]; ++e) fn(adj_[e]);
    }

private:
    uint32_t nv_ = 0;
    Vec<uint8_t> seen_;
    Vec<uint32_t> start_, adj_;
};

// Drops the instructions with gone[i] set and moves the block starts along
template <class Func> bool compact(Func& f, const Vec<uint8_t>& gone) {
    uint32_t n = 0, b = 0;
    for (uint32_t i = 0; i < f.code.size(); ++i) {
        while (b < f.blocks() && f.block_start[b] == i) f.block_start[b++] = n;
        if (!gone[i]) f.code[n++] = f.code[i];
    }
    while (b < f.blocks()) f.block_start[b++] = n;
    return f.code.resize(n);
}

} // namespace fb::bcm::cg
