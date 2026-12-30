// NVIDIA Maxwell / Pascal programmable shader objects: SM50/SM52/SM60/SM61 compile, placement and inline upload
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "pipe.h"
#include "core/mem.h"

namespace fb::max {
namespace {

constexpr uint32_t kI2mLaunchDma = 0x01b0, kI2mPitch = 1, kI2mFlush = 1u << 4;
constexpr uint32_t kI2mChunk = 8000;

bool code_grow(Device& d, uint64_t bytes) {
    PipeCtx& c = ctx(d);
    const Mem old = c.code;
    const uint64_t used = old.size - kCodePad;
    uint64_t size = used;
    while (size < used + bytes) size <<= 1;
    if (size > kCodeMax) return false;
    const Mem m = d.alloc(d.gpu_heap, size + kCodePad, 0x1000);
    if (!m || !fence_wait(c.gr, fence_emit(c.gr))) return false;
    for (uint64_t done = 0; done < used;) {
        constexpr uint32_t kRow = 1u << 15;
        const uint32_t rows = static_cast<uint32_t>((used - done) / kRow < kRow ? (used - done) / kRow : kRow);
        const uint32_t w = rows ? kRow : static_cast<uint32_t>(used - done), h = rows ? rows : 1;
        CeSurf dst, src;
        dst.va = m.va() + done, src.va = old.va() + done, dst.pitch = src.pitch = kRow;
        if (!ce_copy(d, dst, src, w, h)) return false;
        done += uint64_t{w} * h;
    }
    if (!fence_wait(c.ce, fence_emit(c.ce))) return false;
    d.gpu_heap.release(old.vram, old.size);
    c.code = m;
    c.code_heap.release(used, size - used);
    Pb pb(c.gr, 6);
    if (!pb.ok()) return false;
    pb.sq(k3d, 0x1608, hi(m.va()), lo(m.va()));
    pb.sq(kCp, 0x1608, hi(m.va()), lo(m.va()));
    c.code_dirty = true;
    d.log("pipe: code segment grown to ", size, " bytes");
    return true;
}

Program* compile(Device& d, const gpu::shader::Module& ir, const nvf::Sm20Image* img) {
    PipeCtx& c = ctx(d);
    using gpu::shader::Stage;
    nvf::Sm20Options o;
    o.images = img;
    o.max_local_bytes = nvf::kSm20LocalMax;
    o.color0_broadcast = ir.color0_all;
    for (const gpu::shader::Sampler& s : ir.samplers)
        if (s.unit >= kMaxMaxTex) return nv::no(d, "sampler unit", s.unit), nullptr;
    nvf::Sm20Program sp;
    const char* err = nullptr;
    if (!max_compile(ir, d.chip->sm, o, sp, &err)) return nv::no(d, err ? err : "SM50 compile"), nullptr;
    if (!tls_reserve(d, sp.local_bytes)) return nv::no(d, "no VRAM for the program's local memory", sp.local_bytes), nullptr;
    // Graphics: SPH v3 at 0x30 modulo 0x80 so the 32-byte bundles start 0x80 aligned; compute: no SPH.
    const bool gfx = ir.stage != Stage::kCompute;
    const uint64_t code = sp.code.size() * 4ull, bytes = code + (gfx ? 0x30 : 0);
    uint64_t at = c.code_heap.alloc(bytes, 0x100);
    if (!at && code_grow(d, bytes)) at = c.code_heap.alloc(bytes, 0x100);
    if (!at) return nv::no(d, "code heap full", static_cast<uint32_t>(bytes)), nullptr;
    Program* p = gpu::make<Program>();
    if (!p) return nv::no(d, "out of memory"), c.code_heap.release(at, bytes), nullptr;
    p->stage = ir.stage == Stage::kVertex ? 0 : ir.stage == Stage::kFragment ? 1 : 2;
    p->at = at, p->bytes = bytes, p->off = static_cast<uint32_t>(at + (gfx ? 0x30 : 0));
    p->gprs = static_cast<uint8_t>(sp.gprs), p->local_bytes = sp.local_bytes;
    p->cbuf_mask = sp.cbuf_mask >> 1, p->tex_mask = sp.tex_mask, p->input_mask = sp.attr_mask;
    p->clip_mask = sp.clip_mask, p->writes_depth = sp.writes_depth, p->kills = sp.kills, p->early_z = sp.early_depth;
    p->dual_source = sp.dual_source;
    __builtin_memcpy(p->out_words, sp.out_words, sizeof p->out_words);
    p->shared_bytes = sp.shared_bytes, p->sbuf_mask = sp.sbuf_mask, p->barriers = sp.barriers, p->img_units = sp.img_units;
    p->stores = sp.stores;
    serialize_if_busy(d);
    if (!i2m_write(d, c.code.va() + p->off, sp.code.data(), static_cast<uint32_t>(code)))
        return nv::no(d, "push buffer"), program_destroy(d, p), nullptr;
    c.code_dirty = true;
    return p;
}

} // namespace

bool i2m_write(Device& d, uint64_t va, const void* src, uint32_t bytes) {
    PipeCtx& c = ctx(d);
    const auto* s = static_cast<const uint8_t*>(src);
    while (bytes) {
        const uint32_t n = bytes < kI2mChunk * 4 ? bytes : kI2mChunk * 4, words = (n + 3) / 4;
        Pb pb(c.gr, 8 + words);
        if (!pb.ok()) return false;
        pb.sq(kI2m, 0x0180, n, 1);
        pb.sq(kI2m, 0x0188, hi(va), lo(va));
        pb.one_inc(kI2m, kI2mLaunchDma, 1 + words);
        pb.word(kI2mPitch | kI2mFlush);
        for (uint32_t i = 0; i < words; ++i) {
            uint32_t w = 0;
            __builtin_memcpy(&w, s + i * 4, i * 4 + 4 <= n ? 4 : n - i * 4);
            pb.word(abi::le32_to_cpu(w));
        }
        s += n, va += n, bytes -= n;
    }
    return true;
}

bool tls_reserve(Device& d, uint32_t bytes) {
    PipeCtx& c = ctx(d);
    if (bytes <= c.tls_thread) return true;
    if (bytes > nvf::kSm20LocalMax || !fence_wait(c.gr, fence_emit(c.gr))) return false;
    const uint64_t old = c.tls.size;
    d.gpu_heap.release(c.tls.vram, old);
    Mem m = d.alloc(d.gpu_heap, nv::gf100::tls_bytes(bytes, 64, d.gr.topo.tpc_total), 0x20000);
    const bool grown = static_cast<bool>(m);
    if (!grown) m = d.alloc(d.gpu_heap, old, 0x20000);
    if (!m) return d.fail("pipe: TLS area lost");
    c.tls = m;
    if (grown) c.tls_thread = bytes;
    Pb pb(c.gr, kCpSetupWords);
    if (!pb.ok()) return false;
    pb.sq(k3d, 0x0790, hi(m.va()), lo(m.va()), static_cast<uint32_t>(m.size >> 32), static_cast<uint32_t>(m.size));
    emit_cp_setup(d, pb);
    if (grown) d.log("pipe: TLS area grown to ", bytes, " bytes per thread");
    return grown;
}

Program* program_create(Device& d, const gpu::shader::Module& ir) {
    using gpu::shader::Stage;
    if (ir.stage != Stage::kVertex && ir.stage != Stage::kFragment && ir.stage != Stage::kCompute)
        return nv::no(d, "shader stage", nv::ev(ir.stage)), nullptr;
    if (!ir.images.empty()) {
        Program* p = gpu::make<Program>();
        if (!p) return nv::no(d, "out of memory"), nullptr;
        p->stage = ir.stage == Stage::kVertex ? 0 : ir.stage == Stage::kFragment ? 1 : 2, p->img_shell = true;
        return p;
    }
    return compile(d, ir, nullptr);
}

Program* program_variant(Device& d, Program& shell, const gpu::shader::Module& ir, const nvf::Sm20Image* key) {
    for (Program* v = shell.img_variants; v; v = v->img_next) {
        bool same = true;
        for (uint32_t u = 0; u < 32 && same; ++u) same = v->img_key[u] == key[u];
        if (same) return v->img_failed ? nullptr : v;
    }
    Program* v = compile(d, ir, key);
    if (!v) {
        v = gpu::make<Program>();
        if (!v) return nullptr;
        v->stage = shell.stage, v->img_failed = true;
    }
    for (uint32_t u = 0; u < 32; ++u) v->img_key[u] = key[u];
    v->img_next = shell.img_variants, shell.img_variants = v;
    return v->img_failed ? nullptr : v;
}

void program_destroy(Device& d, Program* p) {
    if (!p) return;
    for (Program* v = p->img_variants; v;) {
        Program* n = v->img_next;
        program_destroy(d, v);
        v = n;
    }
    pipe_forget(d, p);
    if (p->bytes) ctx(d).code_heap.release(p->at, p->bytes);
    gpu::destroy(p);
}

} // namespace fb::max
