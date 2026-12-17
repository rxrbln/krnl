// Intel 3D pipeline infrastructure: batch arena, submission, engine ordering and the kernel heap
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "render.h"
#include "drivers/intel-xe/eu/gen.h"
#include "core/mem.h"

namespace fb::INTEL_NS {

namespace {

// A chunk holds one batch: indirect state (inline constant buffers up to 16 x 64 KiB per stage) and commands.
constexpr uint64_t kArenaBytes = 16ull << 20, kChunkMax = 4ull << 20, kKernelChunk = 4ull << 20;
// BSpec 56653 (quoted in Mesa anv_shader_heap.c): EUs may prefetch up to 3584 bytes past a kernel
constexpr uint64_t kPrefetchGuard = 4096;

uint32_t align_up(uint32_t v, uint32_t a) { return (v + a - 1) & ~(a - 1); }

// Waits for the submissions that still use [start, end) of the arena: always the oldest ones.
bool arena_reserve(Device& d, uint64_t start, uint64_t end) {
    Render& r = *d.r3d;
    for (; r.pending_first < r.pending.size(); ++r.pending_first) {
        const Render::Pending& p = r.pending[r.pending_first];
        if (p.start >= end || start >= p.end) break;
        if (!engine_wait(*d.rcs, p.seqno)) return false;
    }
    // drop the finished half of the list
    if (const size_t n = r.pending_first; n >= 64 && n * 2 >= r.pending.size()) {
        for (size_t k = n; k < r.pending.size(); ++k) r.pending[k - n] = r.pending[k];
        for (size_t k = 0; k < n; ++k) r.pending.pop();
        r.pending_first = 0;
    }
    return true;
}

} // namespace

uint32_t* Batch::dw(uint32_t n) {
    const size_t at = cmd.size();
    if (oom || !cmd.resize(at + n)) {
        oom = true;
        return nullptr;
    }
    for (uint32_t i = 0; i < n; ++i) cmd[at + i] = 0;
    return cmd.data() + at;
}

uint32_t Batch::alloc(uint32_t bytes, uint32_t align, uint32_t** p) {
    const uint32_t at = align_up(static_cast<uint32_t>(state.size() * 4), align < 4 ? 4 : align);
    const uint32_t end = align_up(at + bytes, 4);
    *p = nullptr;
    if (oom || end > kChunkMax / 2 || !state.resize(end / 4)) {
        oom = true;
        return 0;
    }
    for (uint32_t i = at / 4; i < end / 4; ++i) state[i] = 0;
    *p = state.data() + at / 4;
    return at;
}

void Batch::reloc_cmd(const uint32_t* at) {
    if (!relocs.push(static_cast<uint32_t>(at - cmd.data()))) oom = true;
}

void Batch::reloc_state(uint32_t byte_off, bool to_bulk) {
    if (!relocs.push(byte_off / 4 | kRelocState | (to_bulk ? kRelocBulk : 0u))) oom = true;
}

uint32_t Batch::put(const void* data, uint32_t bytes, uint32_t align) {
    uint32_t* p = nullptr;
    const uint32_t off = alloc(bytes, align, &p);
    if (p) __builtin_memcpy(p, data, bytes);
    return off;
}

bool engine_order(Device& d, Engine& next) {
    Engine* other = &next == d.rcs ? d.bcs : d.rcs;
    return !other || !other->ok || (other == d.rcs ? render_idle(d) : engine_idle(*other));
}

bool gpu_idle(Device& d) {
    bool ok = true;
    if (d.bcs && d.bcs->ok) ok &= engine_idle(*d.bcs);
    if (d.rcs && d.rcs->ok) ok &= render_idle(d);
    return ok;
}

bool render_idle(Device& d) { return (!d.r3d || draws_submit(d)) && engine_idle(*d.rcs); }

void cpu_write(volatile uint8_t* p, const uint8_t* s, uint32_t bytes) {
    uint32_t i = 0;
    for (; i < bytes && (reinterpret_cast<uintptr_t>(p + i) & 7); ++i) p[i] = s[i];
    for (; bytes - i >= 8; i += 8) {
        uint64_t v;
        __builtin_memcpy(&v, s + i, 8);
        *reinterpret_cast<volatile uint64_t*>(p + i) = v;
    }
    for (; i < bytes; ++i) p[i] = s[i];
}

// Copies the staged batch into the next arena chunk and adds it to the open request.
bool submit(Device& d, Batch& b);

bool render_submit(Device& d, Batch& b) {
    if (draws_submit(d) && submit(d, b)) return true;
    d.r3d->d16 = -1; // the batch may not have programmed what emit_draw recorded
    return false;
}

bool draws_submit(Device& d) {
    OpenDraws& o = d.r3d->od;
    bool ok = true;
    if (o.writes.cmd.size()) {
        ok = submit(d, o.writes);
        o.writes.reset();
    }
    if (!o.open) return ok;
    o.open = false;
    emit_finish(o.draws);
    ok = submit(d, o.draws) && ok;
    o.draws.reset(), o.reads.clear(), o.stores.clear();
    if (!ok) d.r3d->d16 = -1;
    return ok;
}

bool submit(Device& d, Batch& b) {
    Render& r = *d.r3d;
    Engine& e = *d.rcs;
    if (b.oom || !r.ok || !e.ok) return false;
    if (uint32_t* p = b.dw(2)) p[0] = kMiBatchEnd;
    const uint64_t state_bytes = align_up(static_cast<uint32_t>(b.state.size() * 4), 64);
    const uint64_t bulk = (state_bytes + b.cmd.size() * 4 + 63) & ~uint64_t{63};
    const uint64_t bytes = (bulk + b.bulk_bytes + kPage - 1) & ~(kPage - 1);
    if (b.oom || bytes > kChunkMax) return false;
    if (r.arena_head + bytes > r.arena.size) {
        // the chunks of the unused tail are older than those at the start
        if (!arena_reserve(d, r.arena_head, r.arena.size)) return false;
        r.arena_head = 0;
    }
    const uint64_t start = r.arena_head;
    if (!arena_reserve(d, start, start + bytes) || !engine_order(d, e)) return false;
    // chunk-relative addresses become GPU addresses
    const uint64_t base = r.arena.gtt + start;
    for (uint32_t at : b.relocs) {
        uint32_t* q = at & kRelocState ? &b.state[at & ~(kRelocState | kRelocBulk)] : &b.cmd[at];
        const uint64_t v = (uint64_t{kWideAddr ? q[1] : 0u} << 32 | q[0]) + base + (at & kRelocBulk ? bulk : 0);
        q[0] = static_cast<uint32_t>(v);
        if (kWideAddr) q[1] = static_cast<uint32_t>(v >> 32);
    }
    volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(mem_cpu(d, r.arena) + start);
    for (size_t i = 0; i < b.state.size(); ++i) p[i] = abi::cpu_to_le32(b.state[i]);
    volatile uint32_t* c = p + state_bytes / 4;
    for (size_t i = 0; i < b.cmd.size(); ++i) c[i] = abi::cpu_to_le32(b.cmd[i]);
    cpu_write(reinterpret_cast<volatile uint8_t*>(p) + bulk, static_cast<const uint8_t*>(b.bulk), b.bulk_bytes);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    if (!request_batch(e, r.arena.gtt + start + state_bytes)) return false;
    r.arena_head = start + bytes;
    return r.pending.push({start, start + bytes, request_seqno(e)});
}


// ---------------------------------------------------------------------------------------------- shaders

// Finds room for s in the instruction memory, in a new chunk when the others are full.
static bool kernel_alloc(Device& d, HwShader& s) {
    Render& r = *d.r3d;
    for (KernelChunk* c : r.kernels)
        if ((s.ksp = c->heap.alloc(s.size, 64))) return s.chunk = c, true;
    const uint64_t want = s.size + 256 + kPrefetchGuard, bytes = want > kKernelChunk ? (want + kPage - 1) & ~uint64_t{kPage - 1} : kKernelChunk;
    auto* c = gpu::make<KernelChunk>();
    if (!c) return false;
    if (!r.kernels.reserve(r.kernels.size() + 1) || !(c->mem = driver_alloc(d, bytes, true)) || !c->heap.init(c->mem.gtt, bytes - kPrefetchGuard)) {
        if (c->mem) mem_free(d, c->mem);
        gpu::destroy(c);
        return false;
    }
    (void)r.kernels.push(c);
    if (!(s.ksp = c->heap.alloc(s.size, 64))) return false;
    s.chunk = c;
    return true;
}

// TG4 as four samples, each on a free unit the driver binds the same texture to
bool lower_gather(const Device& d, const gpu::shader::Module& ir, HwShader& s, eu::CgOptions& o, gpu::shader::Module& out, const char*& err) {
    namespace S = gpu::shader;
    const uint32_t count = hw_caps(d).max_units;
    uint32_t used = 0, gather = 0;
    for (const S::Sampler& t : ir.samplers) used |= t.unit < count ? 1u << t.unit : 0;
    for (const S::Inst& i : ir.code)
        if (i.op == S::Op::kTg4 && i.unit < count) gather |= 1u << i.unit;
    uint8_t unit[eu::kMaxTexUnits] = {};
    for (uint32_t u = 0; u < count; ++u) {
        if (!(gather >> u & 1)) continue;
        const uint32_t f = ~used ? static_cast<uint32_t>(__builtin_ctz(~used)) : count;
        if (f >= count) return err = "texture gather needs a free unit", false;
        used |= 1u << f, s.gather_mask |= 1u << f;
        unit[u] = static_cast<uint8_t>(f), s.gather_src[f] = static_cast<uint8_t>(u);
        o.tex_swizzle[f] = o.tex_swizzle[u];
    }
    return S::lower_gather_lodq(ir, unit, S::kKeepLodq, out) || (err = "out of memory", false);
}

HwShader* shader_create(Device& d, const gpu::shader::Module& ir, const eu::CgOptions& options) {
    auto* s = gpu::make<HwShader>();
    if (!s) return no(d, "out of memory"), nullptr;
    const char* err = nullptr;
    eu::CgOptions o = options;
    o.gen = eu::gen_for(verx10(d)), o.cs_threads = hw_caps(d).cs_threads;
    bool lower = false;
    for (const gpu::shader::Inst& i : ir.code) lower |= i.op == gpu::shader::Op::kTg4 && !hw_caps(d).gather;
    gpu::shader::Module low;
    bool ok = (!lower || lower_gather(d, ir, *s, o, low, err)) && eu::compile(lower ? low : ir, o, s->prog, &err);
    const bool vertices = s->prog.stage == gpu::shader::Stage::kVertex || s->prog.stage == gpu::shader::Stage::kTessEval;
    if (ok && vertices && s->prog.vue_slots > 4 * hw_caps(d).max_vs_rows)
        ok = false, err = "VUE larger than the URB entry";
    if (ok && s->prog.gs_entry_rows > (hw_caps(d).gs_streams ? hw_caps(d).max_vs_rows : kMaxGsRows)) ok = false, err = "geometry or control shader output larger than a URB entry";
    if (!ok) {
        d.log("render: shader runs in software:", ~0ull, err ? err : "?");
        (void)no(d, err ? err : "EU compile");
        gpu::destroy(s);
        return nullptr;
    }
    s->size = s->prog.code.size() * 4;
    if (!kernel_alloc(d, *s) && !(shaders_trim(d, 0) && kernel_alloc(d, *s))) {
        d.log("render: no kernel memory for shader bytes ", s->size);
        (void)no(d, "no kernel memory");
        gpu::destroy(s);
        return nullptr;
    }
    (void)draws_submit(d); // the next batch invalidates the instruction cache
    volatile uint32_t* p = reinterpret_cast<volatile uint32_t*>(mem_cpu(d, s->chunk->mem) + (s->ksp - s->chunk->mem.gtt));
    for (size_t i = 0; i < s->prog.code.size(); ++i) p[i] = abi::cpu_to_le32(s->prog.code[i]);
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
    return s;
}

void shader_destroy(HwShader* s) {
    if (!s) return;
    s->chunk->heap.release(s->ksp, s->size);
    gpu::destroy(s);
}

void fence_hook(Device& d) {
    FbDev& b = fbdev(d);
    // The last request of either engine; a reset completes what it took
    b.hw_fence = [](FbDev* self) {
        Device& dv = dev(self);
        if (dv.r3d) (void)draws_submit(dv);
        return uint64_t{dv.bcs ? request_seqno(*dv.bcs) : 0u} << 32 | (dv.rcs ? request_seqno(*dv.rcs) : 0u);
    };
    b.hw_fence_passed = [](FbDev* self, uint64_t token) {
        Device& dv = dev(self);
        return (!dv.rcs || engine_poll(*dv.rcs, static_cast<uint32_t>(token))) &&
               (!dv.bcs || engine_poll(*dv.bcs, static_cast<uint32_t>(token >> 32)));
    };
}

void work_hook(Device& d) {
    fbdev(d).hw_work = [](FbDev* self, uint32_t n, GpuWork& w) {
        Device& dv = dev(self);
        Engine* const engines[] = {dv.rcs, dv.bcs};
        if (n >= sizeof(engines) / sizeof(*engines)) return false;
        Engine* e = engines[n];
        w = e ? GpuWork{e->work, e->seqno + 1, request_seqno(*e), seqno_done(*e)} : GpuWork{};
        return true;
    };
}

bool render_init(Device& d) {
    if (!d.rcs || !d.rcs->ok) return false;
    auto* r = gpu::make<Render>();
    if (!r) return d.fail("render: out of memory");
    d.r3d = r;
    if (!(r->arena = mem_alloc(d, kArenaBytes, true))) return d.fail("render: arena allocation failed");
    r->ok = true;
    return true;
}

} // namespace fb::INTEL_NS
