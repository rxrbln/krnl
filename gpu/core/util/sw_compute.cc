// Software execution of compute shaders: workgroups of interpreted invocation groups, storage buffers,
// shared memory, storage images and atomics
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/mem.h"
#include "core/shader/fmath.h"
#include "core/util/sw_fmt.h"
#include "core/util/sw_mem.h"
#include "core/util/sw_pipe.h"
#include "core/util/sw_pool.h"
#include "core/util/sw_tex.h"

#include <atomic>

namespace gpu::sw {
namespace {

namespace ip = gpu::shader::interp;
using shader::AtomOp;
using shader::Op;
using shader::Sem;
using shader::TexTarget;

template <PipeFmt F> FmtOps fmt_ops() {
    FmtOps o;
    o.bytes = Px<F>::kBytes;
    if constexpr (px_int<F>()) {
        o.unpack_i = Px<F>::unpack_i, o.pack_i = Px<F>::pack_i;
    } else {
        o.unpack = Px<F>::unpack, o.pack = Px<F>::pack;
    }
    return o;
}

bool select_ops(PipeFmt f, FmtOps& o) {
    switch (f) {
#define SW_CS_FMT(n) \
    case PipeFmt::n: o = fmt_ops<PipeFmt::n>(); return true;
        SW_COLOR_FORMATS(SW_CS_FMT)
#undef SW_CS_FMT
    default: return false;
    }
}

Buf range(uint8_t* vram, uint64_t vram_size, const pipe::Mem& m) {
    Buf b;
    if (!m.size || m.vram >= vram_size) return b;
    b.p = mem_at(vram, m.vram);
    b.size = m.size < vram_size - m.vram ? m.size : vram_size - m.vram;
    return b;
}

void init_image(ImgUnit& u, uint8_t* vram, uint64_t vram_size, const pipe::Image& im) {
    u = ImgUnit{};
    const pipe::Texture& t = im.tex;
    pipe::LinearImage view;
    if (!select_ops(t.fmt, u.ops) || !pipe::linear_image(im, view)) return;
    const Buf all = range(vram, vram_size, t.mem);
    if (!all.p || view.offset > all.size || view.slice * view.d > all.size - view.offset) return;
    u.w = view.w, u.h = view.h, u.d = view.d;
    u.slice = view.slice, u.pitch = view.pitch;
    u.base = all.p + view.offset, u.fmt = t.fmt, u.ok = true;
}

// Texel address of image coordinates (x, y, layer / slice per target), nullptr outside the level
uint8_t* texel(const ImgUnit& u, TexTarget tgt, const ip::Reg& c, uint32_t l) {
    if (!u.ok) return nullptr;
    const uint32_t x = c.v[0][l];
    uint32_t y = 0, z = 0;
    switch (tgt) {
    case TexTarget::k1D: case TexTarget::kBuffer: break;
    case TexTarget::k1DArray: z = c.v[1][l]; break;
    case TexTarget::k2D: y = c.v[1][l]; break;
    default: y = c.v[1][l], z = c.v[2][l]; break;
    }
    if (x >= u.w || y >= u.h || z >= u.d) return nullptr;
    return u.base + z * u.slice + uint64_t{y} * u.pitch + uint64_t{x} * u.ops.bytes;
}

uint32_t atom(AtomOp op, uint32_t old, uint32_t v, uint32_t cmp) {
    switch (op) {
    case AtomOp::kAdd: return old + v;
    case AtomOp::kIMin: return static_cast<int32_t>(v) < static_cast<int32_t>(old) ? v : old;
    case AtomOp::kIMax: return static_cast<int32_t>(v) > static_cast<int32_t>(old) ? v : old;
    case AtomOp::kUMin: return v < old ? v : old;
    case AtomOp::kUMax: return v > old ? v : old;
    case AtomOp::kAnd: return old & v;
    case AtomOp::kOr: return old | v;
    case AtomOp::kXor: return old ^ v;
    case AtomOp::kXchg: return v;
    case AtomOp::kCmpXchg: return old == cmp ? v : old;
    }
    return old;
}

std::atomic_flag gUnalignedAtom = ATOMIC_FLAG_INIT;

// Read-modify-write of a little-endian dword that workgroups on other threads may update at the same time
uint32_t atom_rmw(uint8_t* p, AtomOp op, uint32_t v, uint32_t cmp) {
    if (reinterpret_cast<uintptr_t>(p) & 3) {
        while (gUnalignedAtom.test_and_set(std::memory_order_acquire)) {}
        const uint32_t old = ld32(p);
        st32(p, atom(op, old, v, cmp));
        gUnalignedAtom.clear(std::memory_order_release);
        return old;
    }
    auto* ap = reinterpret_cast<uint32_t*>(p);
    uint32_t raw = __atomic_load_n(ap, __ATOMIC_RELAXED);
    for (;;) {
        const uint32_t old = abi::le32_to_cpu(raw);
        if (__atomic_compare_exchange_n(ap, &raw, abi::cpu_to_le32(atom(op, old, v, cmp)), false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
            return old;
    }
}

inline uint32_t atom_ld(const uint8_t* p) {
    if (reinterpret_cast<uintptr_t>(p) & 3) return ld32(p);
    return abi::le32_to_cpu(__atomic_load_n(reinterpret_cast<const uint32_t*>(p), __ATOMIC_RELAXED));
}

// One dword of a buffer, nullptr when it is not completely inside; addresses wrap at 32 bits as on the GPUs
inline uint8_t* dword(const Buf& b, uint32_t a) { return (a & 3u) || a > b.size || 4u > b.size - a ? nullptr : b.p + a; }

struct Inputs {
    int32_t local = -1, group = -1, num = -1, global = -1, index = -1;
};

void mem_access(void* user, const ip::MemReq& q);

void set_inputs(ip::Machine& m, const Inputs& in, const uint32_t* ls, const uint32_t* g, const uint32_t* ng,
                uint32_t first, uint32_t threads) {
    for (uint32_t l = 0; l < ip::kLanes; ++l) {
        const uint32_t i = first + l < threads ? first + l : threads - 1;
        const uint32_t id[3] = {i % ls[0], i / ls[0] % ls[1], i / (ls[0] * ls[1])};
        for (uint32_t c = 0; c < 3; ++c) {
            if (in.local >= 0) m.in(in.local)->v[c][l] = id[c];
            if (in.group >= 0) m.in(in.group)->v[c][l] = g[c];
            if (in.num >= 0) m.in(in.num)->v[c][l] = ng[c];
            if (in.global >= 0) m.in(in.global)->v[c][l] = g[c] * ls[c] + id[c];
        }
        if (in.index >= 0) m.in(in.index)->v[0][l] = i;
    }
}

struct Run {
    uint8_t* vram = nullptr;
    uint64_t vram_size = 0;
    StageMem cs;
    ip::Machine m;
    TexStage tex;
    Vec<ip::Machine::Context*> ctx;
    Vec<uint8_t> done, shared;
    ~Run() {
        for (ip::Machine::Context* c : ctx) gpu::destroy(c);
    }
};

bool dispatch(Run& r, const ip::Program* prog, const pipe::State& st, const uint32_t* ng) {
    const ip::Info& inf = ip::info(prog);
    ip::Machine& m = r.m;
    if (!m.bind(prog)) return false;
    for (uint32_t b = 0; b < pipe::kMaxCbufs; ++b) {
        const pipe::CBuf& cb = st.cb[2][b];
        if (cb.cpu) {
            m.set_cbuf(static_cast<uint16_t>(b), cb.cpu, cb.bytes);
        } else {
            pipe::Mem mm = cb.mem;
            if (cb.bytes && cb.bytes < mm.size) mm.size = cb.bytes;
            const Buf c = range(r.vram, r.vram_size, mm);
            if (c.p) m.set_cbuf(static_cast<uint16_t>(b), c.p, c.size);
        }
    }
    tex_stage_init(r.tex, r.vram, r.vram_size, st.tex[2]);
    m.set_tex(tex_sample, &r.tex);
    Inputs in;
    for (uint32_t i = 0; i < inf.inputs; ++i) {
        const Sem s = ip::input(prog, i).sem;
        const int32_t v = static_cast<int32_t>(i);
        if (s == Sem::kLocalId) in.local = v;
        else if (s == Sem::kGroupId) in.group = v;
        else if (s == Sem::kNumGroups) in.num = v;
        else if (s == Sem::kGlobalId) in.global = v;
        else if (s == Sem::kLocalIndex) in.index = v;
    }
    const uint32_t* ls = inf.local_size;
    const uint32_t threads = ls[0] * ls[1] * ls[2], groups = (threads + ip::kLanes - 1) / ip::kLanes;
    auto lanes = [&](uint32_t g) {
        const uint32_t left = threads - g * ip::kLanes;
        return left >= ip::kLanes ? ip::kAllLanes : (1u << left) - 1;
    };
    const uint64_t total_wg = uint64_t{ng[0]} * ng[1] * ng[2];
    const int nt = total_wg >= 4 ? sw_pool::ncpus() : 1;
    if (nt > 1) {
        std::atomic<bool> failed{false};
        sw_pool::parallel(nt, [&](int tid) {
            const uint64_t w0 = (uint64_t(tid) * total_wg) / uint64_t(nt);
            const uint64_t w1 = (uint64_t(tid + 1) * total_wg) / uint64_t(nt);
            if (w0 >= w1) return;
            ip::Machine wm;
            Vec<uint8_t> wshared, wdone;
            Vec<ip::Machine::Context*> wctx;
            struct CtxGuard {
                Vec<ip::Machine::Context*>& v;
                ~CtxGuard() {
                    for (ip::Machine::Context* c : v) gpu::destroy(c);
                }
            } const guard{wctx};
            if (!wm.clone_from(m) || !wshared.resize(inf.shared_bytes)) {
                failed.store(true, std::memory_order_relaxed);
                return;
            }
            StageMem wcs = r.cs;
            wcs.shared = {wshared.data(), inf.shared_bytes};
            wcs.m = &wm;
            wm.set_mem(mem_access, &wcs);
            if (inf.barrier) {
                if (!wdone.resize(groups)) {
                    failed.store(true, std::memory_order_relaxed);
                    return;
                }
                while (wctx.size() < groups) {
                    ip::Machine::Context* c = gpu::make<ip::Machine::Context>();
                    if (!c || !wctx.push(c) || !wm.fork(*c)) {
                        if (wctx.empty() || wctx.back() != c) gpu::destroy(c);
                        failed.store(true, std::memory_order_relaxed);
                        return;
                    }
                }
            }
            const uint64_t nxy = uint64_t{ng[0]} * ng[1];
            for (uint64_t wi = w0; wi < w1; ++wi) {
                const uint32_t g3[3] = {
                    static_cast<uint32_t>(wi % ng[0]),
                    static_cast<uint32_t>((wi / ng[0]) % ng[1]),
                    static_cast<uint32_t>(wi / nxy),
                };
                if (inf.shared_bytes) __builtin_memset(wshared.data(), 0, inf.shared_bytes);
                if (!inf.barrier) {
                    for (uint32_t g = 0; g < groups; ++g) {
                        set_inputs(wm, in, ls, g3, ng, g * ip::kLanes, threads);
                        wm.run(lanes(g), false);
                    }
                    continue;
                }
                bool left = true;
                for (uint32_t g = 0; g < groups; ++g) {
                    wm.swap(*wctx[g]);
                    set_inputs(wm, in, ls, g3, ng, g * ip::kLanes, threads);
                    wm.start(lanes(g), false, true);
                    wdone[g] = wm.resume();
                    wm.swap(*wctx[g]);
                }
                while (left) {
                    left = false;
                    for (uint32_t g = 0; g < groups; ++g) {
                        if (wdone[g]) continue;
                        wm.swap(*wctx[g]);
                        wdone[g] = wm.resume();
                        wm.swap(*wctx[g]);
                        left |= !wdone[g];
                    }
                }
            }
        });
        return !failed.load(std::memory_order_relaxed);
    }
    if (!r.shared.resize(inf.shared_bytes)) return false;
    r.cs.shared = {r.shared.data(), inf.shared_bytes};
    if (inf.barrier) {
        if (!r.done.resize(groups)) return false;
        while (r.ctx.size() < groups) {
            ip::Machine::Context* c = gpu::make<ip::Machine::Context>();
            if (!c || !r.ctx.push(c)) {
                gpu::destroy(c);
                return false;
            }
            if (!m.fork(*c)) return false;
        }
    }
    uint32_t g3[3];
    for (g3[2] = 0; g3[2] < ng[2]; ++g3[2])
        for (g3[1] = 0; g3[1] < ng[1]; ++g3[1])
            for (g3[0] = 0; g3[0] < ng[0]; ++g3[0]) {
                if (inf.shared_bytes) __builtin_memset(r.shared.data(), 0, inf.shared_bytes);
                if (!inf.barrier) {
                    for (uint32_t g = 0; g < groups; ++g) {
                        set_inputs(m, in, ls, g3, ng, g * ip::kLanes, threads);
                        m.run(lanes(g), false);
                    }
                    continue;
                }
                // Every group runs up to the next barrier before any continues past it
                bool left = true;
                for (uint32_t g = 0; g < groups; ++g) {
                    m.swap(*r.ctx[g]);
                    set_inputs(m, in, ls, g3, ng, g * ip::kLanes, threads);
                    m.start(lanes(g), false, true);
                    r.done[g] = m.resume();
                    m.swap(*r.ctx[g]);
                }
                while (left) {
                    left = false;
                    for (uint32_t g = 0; g < groups; ++g) {
                        if (r.done[g]) continue;
                        m.swap(*r.ctx[g]);
                        r.done[g] = m.resume();
                        m.swap(*r.ctx[g]);
                        left |= !r.done[g];
                    }
                }
            }
    return true;
}

} // namespace

namespace {

void mem_access(void* user, const ip::MemReq& q);

} // namespace

void stage_mem_init(StageMem& m, ip::Machine& runner, uint8_t* vram, uint64_t vram_size, const pipe::Mem* sb, uint32_t nsb, const pipe::Image* img,
                    uint32_t nimg) {
    for (uint32_t i = 0; i < nsb; ++i) m.sb[i] = range(vram, vram_size, sb[i]);
    for (uint32_t i = 0; i < nimg; ++i) init_image(m.img[i], vram, vram_size, img[i]);
    m.m = &runner;
    runner.set_mem(mem_access, &m);
}

namespace {

void mem_access(void* user, const ip::MemReq& q) {
    const StageMem& cs = *static_cast<const StageMem*>(user);
    const uint32_t writers = cs.writers >> (ip::kLanes * cs.m->group());
    ip::Reg& d = *q.dst;
    const ip::Reg& a = *q.src[0];
    const ip::Reg& s = *q.src[1];
    // Fast paths for 2D RGBA8/BGRA8/R8 storage image loads and writes (filters, blur, YUV->RGB compute).
    if (q.op == Op::kLdImg && q.target == TexTarget::k2D) {
        const ImgUnit& u = cs.img[q.unit];
        if (u.ok && (u.fmt == PipeFmt::kR8G8B8A8Unorm || u.fmt == PipeFmt::kB8G8R8A8Unorm)) {
            const bool bgra = u.fmt == PipeFmt::kB8G8R8A8Unorm;
            for (uint32_t l = 0; l < ip::kLanes; ++l) {
                if (!(q.lanes >> l & 1)) continue;
                const uint32_t x = a.v[0][l], y = a.v[1][l];
                if (x < u.w && y < u.h) {
                    const uint8_t* p = u.base + uint64_t{y} * u.pitch + uint64_t{x} * 4u;
                    d.v[0][l] = fmath::bits(un8(bgra ? p[2] : p[0]));
                    d.v[1][l] = fmath::bits(un8(p[1]));
                    d.v[2][l] = fmath::bits(un8(bgra ? p[0] : p[2]));
                    d.v[3][l] = fmath::bits(un8(p[3]));
                } else {
                    d.v[0][l] = d.v[1][l] = d.v[2][l] = d.v[3][l] = 0u;
                }
            }
            return;
        }
        if (u.ok && u.fmt == PipeFmt::kR8Unorm) {
            const uint32_t one = fmath::bits(1.0f);
            for (uint32_t l = 0; l < ip::kLanes; ++l) {
                if (!(q.lanes >> l & 1)) continue;
                const uint32_t x = a.v[0][l], y = a.v[1][l];
                d.v[0][l] = (x < u.w && y < u.h) ? fmath::bits(un8(u.base[uint64_t{y} * u.pitch + x])) : 0u;
                d.v[1][l] = d.v[2][l] = 0u;
                d.v[3][l] = one;
            }
            return;
        }
    }
    if (q.op == Op::kStImg && q.target == TexTarget::k2D) {
        const ImgUnit& u = cs.img[q.unit];
        auto to_u8 = [](uint32_t bits) -> uint8_t {
            float v = fmath::from_bits(bits);
            v = v > 0.0f ? (v < 1.0f ? v : 1.0f) : 0.0f;
            return static_cast<uint8_t>(v * 255.0f + 0.5f);
        };
        if (u.ok && (u.fmt == PipeFmt::kR8G8B8A8Unorm || u.fmt == PipeFmt::kB8G8R8A8Unorm)) {
            const uint32_t active = q.lanes & writers;
            const bool bgra = u.fmt == PipeFmt::kB8G8R8A8Unorm;
            for (uint32_t l = 0; l < ip::kLanes; ++l) {
                if (!(active >> l & 1)) continue;
                const uint32_t x = a.v[0][l], y = a.v[1][l];
                if (x >= u.w || y >= u.h) continue;
                uint8_t* p = u.base + uint64_t{y} * u.pitch + uint64_t{x} * 4u;
                const uint8_t r = to_u8(s.v[0][l]), g = to_u8(s.v[1][l]), b = to_u8(s.v[2][l]), al = to_u8(s.v[3][l]);
                p[0] = bgra ? b : r;
                p[1] = g;
                p[2] = bgra ? r : b;
                p[3] = al;
            }
            return;
        }
        if (u.ok && u.fmt == PipeFmt::kR8Unorm) {
            const uint32_t active = q.lanes & writers;
            for (uint32_t l = 0; l < ip::kLanes; ++l) {
                if (!(active >> l & 1)) continue;
                const uint32_t x = a.v[0][l], y = a.v[1][l];
                if (x >= u.w || y >= u.h) continue;
                u.base[uint64_t{y} * u.pitch + x] = to_u8(s.v[0][l]);
            }
            return;
        }
    }
    for (uint32_t l = 0; l < ip::kLanes; ++l) {
        if (!(q.lanes >> l & 1)) continue;
        const bool w = writers >> l & 1;
        switch (q.op) {
        case Op::kLdG:
        case Op::kLdS:
        case Op::kStG:
        case Op::kStS: {
            const Buf& b = q.op == Op::kLdG || q.op == Op::kStG ? cs.sb[q.unit] : cs.shared;
            const bool st = q.op == Op::kStG || q.op == Op::kStS;
            for (uint32_t c = 0; c < 4; ++c) {
                if (!(q.mask >> c & 1)) continue;
                uint8_t* p = dword(b, a.v[0][l] + 4u * c);
                if (st) {
                    if (p && w) st32(p, s.v[c][l]);
                } else {
                    d.v[c][l] = p ? ld32(p) : 0;
                }
            }
            break;
        }
        case Op::kAtomG:
        case Op::kAtomS: {
            uint8_t* p = dword(q.op == Op::kAtomG ? cs.sb[q.unit] : cs.shared, a.v[0][l]);
            uint32_t old = 0;
            if (p && q.op == Op::kAtomG) {
                old = w ? atom_rmw(p, q.atom, s.v[0][l], q.src[2]->v[0][l]) : atom_ld(p);
            } else if (p) {
                // Shared memory belongs to one workgroup, whose invocation groups run on one thread
                old = ld32(p);
                if (w) st32(p, atom(q.atom, old, s.v[0][l], q.src[2]->v[0][l]));
            }
            d.v[0][l] = old;
            break;
        }
        case Op::kLdImg:
        case Op::kStImg:
        case Op::kAtomImg: {
            const ImgUnit& u = cs.img[q.unit];
            uint8_t* p = texel(u, q.target, a, l);
            if (q.op == Op::kAtomImg) {
                const bool w32 = u.fmt == PipeFmt::kR32Uint || u.fmt == PipeFmt::kR32Sint || (u.fmt == PipeFmt::kR32Float && q.atom == AtomOp::kXchg);
                uint32_t old = 0;
                if (p && w32) old = w ? atom_rmw(p, q.atom, s.v[0][l], q.src[2]->v[0][l]) : atom_ld(p);
                d.v[0][l] = old;
            } else if (q.op == Op::kLdImg) {
                uint32_t v[4] = {0, 0, 0, 0};
                // A texel outside is zero, components the format lacks keep their value
                if (!p && u.ok && pipe::fmt_info(u.fmt).comps < 4) v[3] = u.ops.unpack_i ? 1u : fmath::bits(1.0f);
                if (p && u.ops.unpack_i) {
                    u.ops.unpack_i(p, v);
                } else if (p) {
                    float f[4];
                    u.ops.unpack(p, f);
                    for (uint32_t c = 0; c < 4; ++c) v[c] = fmath::bits(f[c]);
                }
                for (uint32_t c = 0; c < 4; ++c) d.v[c][l] = v[c];
            } else if (p && w) {
                uint32_t v[4];
                for (uint32_t c = 0; c < 4; ++c) v[c] = s.v[c][l];
                if (u.ops.pack_i) {
                    u.ops.pack_i(v, p);
                } else {
                    float f[4];
                    for (uint32_t c = 0; c < 4; ++c) f[c] = fmath::from_bits(v[c]);
                    u.ops.pack(f, p);
                }
            }
            break;
        }
        default: break;
        }
    }
}

} // namespace

bool sw_pipe_dispatch(uint8_t* vram, uint64_t vram_size, const pipe::State& st, const pipe::Dispatch& d) {
    uint32_t ng[3] = {d.groups[0], d.groups[1], d.groups[2]};
    if (d.indirect.size >= 12) {
        const Buf b = range(vram, vram_size, d.indirect);
        if (b.size < 12) return false;
        for (uint32_t k = 0; k < 3; ++k) ng[k] = ld32(b.p + 4 * k);
    }
    if (!ng[0] || !ng[1] || !ng[2] || ng[0] > pipe::kMaxGroups || ng[1] > pipe::kMaxGroups || ng[2] > pipe::kMaxGroups)
        return true;
    // Cap total software compute workgroups so an unprivileged (65535^3) dispatch cannot hang gpu-srv.
    constexpr uint64_t kMaxSwWorkgroups = 1ULL << 20;
    if (static_cast<uint64_t>(ng[0]) * ng[1] > kMaxSwWorkgroups ||
        static_cast<uint64_t>(ng[0]) * ng[1] * ng[2] > kMaxSwWorkgroups) {
        return false;
    }
    ip::Program* own = nullptr;
    const ip::Program* prog = sw_shader_program(st.cs);
    if (!prog && st.cs_ir) prog = own = ip::create(*st.cs_ir);
    if (!prog || ip::info(prog).stage != shader::Stage::kCompute) {
        ip::destroy(own);
        return false;
    }
    Run* r = gpu::make<Run>();
    bool ok = r != nullptr;
    if (ok) {
        r->vram = vram, r->vram_size = vram_size;
        stage_mem_init(r->cs, r->m, vram, vram_size, st.sbuf, pipe::kMaxStorageBufs, st.img, pipe::kMaxImages);
        ok = dispatch(*r, prog, st, ng);
        gpu::destroy(r);
    }
    ip::destroy(own);
    return ok;
}

} // namespace gpu::sw
