// NVIDIA Tesla 3D acceleration: fixed-function FbDev hooks on the 3D class (0x5097/0x8297/...) and 2D SIFC uploads
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Methods per Mesa nv50_3d.xml.h; context setup follows Mesa nv50_screen_init_hwctx(), framebuffer, program,
// linkage and vertex state follow nv50_state_validate.c, nv50_shader_state.c and nv50_vbo.c. Shaders are
// vendor-neutral IR modules compiled by cg/ (docs/nv-tesla-3d.md).

#include "accel.h"
#include "../nv-common/g80_state.h"
#include "core/mem.h"

namespace fb::nvt {

namespace S = gpu::shader;

namespace {

constexpr uint32_t kVtxSegShift = 18, kVtxSegs = 8; // 8 x 256 KiB
constexpr uint32_t kMaxDim = 8192;
constexpr uint32_t kFmtR16 = 0xee;   // G80_SURFACE_FORMAT_R16_UNORM: raw 16-bit copies (Mesa nv50_2d_format)

struct TexBind {
    uint64_t vram;
    uint32_t w, h;
    uint8_t fmt;
    uint32_t pitch; // bytes
    bool linear, clamp_u, clamp_v, mirror_u, mirror_v;
    uint32_t levels;   // > 1: mipmapped, sampled from a block-linear TexMip copy
    uint64_t lvl[abi::kMaxTexLevels]; // VRAM address of each source level
    bool block;        // vram is a TexMip copy
};

// gpu-srv VRAM offsets are relative to the scanout base; the driver pools above them are off limits.
bool to_vram(const Device& d, uint32_t off, uint64_t bytes, uint64_t& vram) {
    vram = d.scanout_vram + off;
    return bytes && uint64_t{off} + bytes <= d.base.vram_bytes;
}

// Linear targets and their 2D resolves need a 64-byte pitch and 256-byte base (DATA_ERROR otherwise).
bool linear_target_ok(const Device& d, uint32_t dst, uint32_t pitch_px) {
    return !((pitch_px * 4) & 63) && !((d.scanout_vram + dst) & 0xff);
}

bool rect_ok(uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    return pitch_px && pitch_px <= kMaxDim && w && h && uint64_t{x} + w <= pitch_px && uint64_t{y} + h <= kMaxDim;
}

uint32_t rows_avail(const Device& d, uint64_t vram, uint32_t pitch_bytes) {
    const uint64_t end = d.scanout_vram + d.base.vram_bytes;
    const uint64_t avail = end > vram ? end - vram : 0;
    const uint64_t cap = uint64_t{kMaxDim} * pitch_bytes;
    return static_cast<uint32_t>((avail < cap ? avail : cap) / pitch_bytes);
}

// Hand the 3D object back from the pipe path before fixed-function use.
void take_3d(Device& d, Pb& pb) {
    if (d.accel->pipe_state) pipe_leave(d, pb);
}

// ---- programs ----

bool ff_compile(Device& d, const S::Module& m, Prog& pr) {
    G80Options o;
    o.max_local_bytes = kG80LocalMax;
    const char* err = nullptr;
    if (!g80_compile(m, o, pr.p, &err)) {
        d.log(err ? err : "cg: compile failed");
        return false;
    }
    if (!tls_reserve(d, pr.p.local_bytes)) {
        d.log("accel3d: no VRAM for the program's local memory");
        return false;
    }
    pr.stage = m.stage;
    for (const S::Io& io : m.stage == S::Stage::kVertex ? m.outputs : m.inputs)
        if (!pr.io.push(io)) return false;
    return code_upload(d, pr);
}

// Fixed-function vertex program: clip = ((pos.xy * scale + offset, z) * w, w), w = 1 / rhw (rhw 0: 1).
// Attribute locations: 0 position, 1 colour, 2 specular, 3/4 texture coordinates; c[1][0] = scale, offset.
bool ff_build_vp(S::Module& m, bool rhw, bool spec, uint32_t ntex) {
    m.stage = S::Stage::kVertex;
    const uint32_t pos = m.input(S::Sem::kGeneric, 0, S::Interp::kSmooth, rhw ? 0xf : 0x7);
    const uint32_t col = m.input(S::Sem::kGeneric, 1);
    const uint32_t sp = spec ? m.input(S::Sem::kGeneric, 2) : 0;
    uint32_t tc[2]{};
    for (uint32_t t = 0; t < ntex; ++t) tc[t] = m.input(S::Sem::kGeneric, static_cast<uint8_t>(3 + t), S::Interp::kSmooth, 0x3);
    const uint32_t opos = m.output(S::Sem::kPosition);
    const uint32_t ocol = m.output(S::Sem::kColor, 0);
    const uint32_t osp = spec ? m.output(S::Sem::kColor, 1) : 0;
    uint32_t otc[2]{};
    for (uint32_t t = 0; t < ntex; ++t) otc[t] = m.output(S::Sem::kTexCoord, static_cast<uint8_t>(t), 0x3);
    m.cbuf(0, 1);
    const uint32_t one = m.imm_f(1.0f, 0.0f, 0.0f, 0.0f);
    const uint32_t r = m.temp(2);
    S::Src w = S::msrc(one, S::swz_rep(0));
    if (rhw) {
        m.emit(S::Op::kSne, S::rdst(r, 0x1), S::isrc(pos, S::swz_rep(3)), S::msrc(one, S::swz_rep(1)));
        m.emit(S::Op::kRcp, S::rdst(r, 0x2), S::isrc(pos, S::swz_rep(3)));
        m.emit(S::Op::kSel, S::rdst(r, 0x4), S::rsrc(r, S::swz_rep(0)), S::rsrc(r, S::swz_rep(1)), S::msrc(one, S::swz_rep(0)));
        w = S::rsrc(r, S::swz_rep(2));
    }
    m.emit(S::Op::kMad, S::rdst(r + 1, 0x3), S::isrc(pos), S::csrc(0, 0), S::csrc(0, 0, S::swz(2, 3, 2, 3)));
    m.emit(S::Op::kMov, S::rdst(r + 1, 0x4), S::isrc(pos));
    m.emit(S::Op::kMov, S::rdst(r + 1, 0x8), S::msrc(one, S::swz_rep(0)));
    m.emit(S::Op::kMul, S::odst(opos), S::rsrc(r + 1), w);
    m.emit(S::Op::kMov, S::odst(ocol), S::isrc(col));
    if (spec) m.emit(S::Op::kMov, S::odst(osp), S::isrc(sp));
    for (uint32_t t = 0; t < ntex; ++t) m.emit(S::Op::kMov, S::odst(otc[t], 0x3), S::isrc(tc[t]));
    return !m.failed();
}

enum class TexEnv : uint8_t { kModulate, kModulate2x, kAdd, kDecal };

struct FpKey {
    uint8_t ntex = 0;
    TexEnv env0 = TexEnv::kModulate, env1 = TexEnv::kModulate;
    bool color_sum = false, fog = false; // fog factor = specular alpha (WARP), colour c[1][0]

    [[nodiscard]] uint32_t bits() const {
        return ntex | uint32_t(env0) << 2 | uint32_t(env1) << 4 | (color_sum ? 1u << 6 : 0u) | (fog ? 1u << 7 : 0u);
    }
};

void tex_env(S::Module& m, TexEnv env, uint32_t col, uint32_t tx, uint32_t tmp, uint32_t two) {
    switch (env) {
    case TexEnv::kModulate: m.emit(S::Op::kMul, S::rdst(col), S::rsrc(col), S::rsrc(tx)); break;
    case TexEnv::kModulate2x:
        m.emit(S::Op::kMul, S::rdst(col), S::rsrc(col), S::rsrc(tx));
        m.emit(S::Op::kMul, S::Dst{S::File::kTemp, 0x7, true, 0, col, S::kNoRel}, S::rsrc(col), S::msrc(two, S::swz_rep(0)));
        break;
    case TexEnv::kAdd:
        m.emit(S::Op::kAdd, S::Dst{S::File::kTemp, 0x7, true, 0, col, S::kNoRel}, S::rsrc(col), S::rsrc(tx));
        m.emit(S::Op::kMul, S::rdst(col, 0x8), S::rsrc(col), S::rsrc(tx));
        break;
    case TexEnv::kDecal: // rgb = prev + t.a * (t - prev), alpha = prev.a
        m.emit(S::Op::kAdd, S::rdst(tmp, 0x7), S::rsrc(tx), S::neg(S::rsrc(col)));
        m.emit(S::Op::kMad, S::rdst(col, 0x7), S::rsrc(tmp), S::rsrc(tx, S::swz_rep(3)), S::rsrc(col));
        break;
    }
}

bool ff_build_fp(S::Module& m, const FpKey& k) {
    m.stage = S::Stage::kFragment;
    const bool spec = k.color_sum || k.fog;
    const uint32_t col = m.input(S::Sem::kColor, 0);
    const uint32_t sp = spec ? m.input(S::Sem::kColor, 1) : 0;
    uint32_t tc[2]{};
    for (uint32_t t = 0; t < k.ntex; ++t) {
        tc[t] = m.input(S::Sem::kTexCoord, static_cast<uint8_t>(t), S::Interp::kSmooth, 0x3);
        m.sampler(static_cast<uint8_t>(t), S::TexTarget::k2D);
    }
    const uint32_t out = m.output(S::Sem::kColor, 0);
    m.cbuf(0, 1);
    const uint32_t two = m.imm_f(2.0f, 0.0f, 0.0f, 0.0f);
    const uint32_t r = m.temp(4);
    m.emit(S::Op::kMov, S::rdst(r), S::isrc(col));
    for (uint32_t t = 0; t < k.ntex; ++t) {
        S::Inst& in = m.emit(S::Op::kTex, S::rdst(r + 1), S::isrc(tc[t], S::swz(0, 1, 1, 1)));
        in.unit = static_cast<uint8_t>(t);
        in.target = S::TexTarget::k2D;
        tex_env(m, t ? k.env1 : k.env0, r, r + 1, r + 2, two);
    }
    if (k.color_sum)
        m.emit(S::Op::kAdd, S::Dst{S::File::kTemp, 0x7, true, 0, r, S::kNoRel}, S::rsrc(r), S::isrc(sp));
    if (k.fog) { // rgb = fog + f * (rgb - fog)
        m.emit(S::Op::kAdd, S::rdst(r + 2, 0x7), S::rsrc(r), S::neg(S::csrc(0, 0)));
        m.emit(S::Op::kMad, S::rdst(r, 0x7), S::rsrc(r + 2), S::isrc(sp, S::swz_rep(3)), S::csrc(0, 0));
    }
    m.emit(S::Op::kMov, S::odst(out), S::rsrc(r));
    return !m.failed();
}

// Cached per key; a failed compile is cached as nullptr so the draw falls back without retrying.
Prog* ff_prog(Device& d, uint32_t key, auto&& build) {
    Accel& a = *d.accel;
    for (size_t i = 0; i < a.ff_key.size(); ++i)
        if (a.ff_key[i] == key) return a.ff[i];
    S::Module m;
    Prog* pr = gpu::make<Prog>();
    if (pr && (!build(m) || !ff_compile(d, m, *pr))) {
        gpu::destroy(pr);
        pr = nullptr;
    }
    if (!a.ff.push(pr)) {
        if (pr) code_free(d, *pr), gpu::destroy(pr);
        return nullptr;
    }
    if (!a.ff_key.push(key)) {
        a.ff.pop();
        if (pr) code_free(d, *pr), gpu::destroy(pr);
        return nullptr;
    }
    return pr;
}

// ---- 2D SIFC uploads (Mesa nv50_sifc_linear_u8 and 32 bpp variant) ----

void sifc_dst(Pb& pb, uint64_t vram, uint32_t fmt, uint32_t pitch, uint32_t width, uint32_t rows) {
    const uint64_t va = kVmBase + vram;
    pb.mthd(k2d, k2dDstFormat, fmt, 1);
    pb.mthd(k2d, k2dDstFormat + 0x14, pitch, width, rows, hi(va), lo(va));
}

// The 2D engine writes no rows past the first into pitch surfaces under 64 bytes (measured on G86): such rows
// go one at a time into a one-row surface at the 256-byte boundary below them, as pipe_write does.
bool sifc_row_setup(Device& d, uint64_t row, uint32_t fmt, uint32_t bpp, uint32_t w) {
    const uint64_t base = row & ~uint64_t{0xff};
    Pb pb(d, 9 + 3 + 11);
    if (!pb.ok()) return false;
    sifc_dst(pb, base, fmt, 262144, 65536, 1);
    pb.mthd(k2d, k2dSifcBitmap, 0, fmt);
    pb.mthd(k2d, k2dSifcWidth, w, 1, 0, 1, 0, 1, 0, static_cast<uint32_t>(row - base) / bpp, 0, 0);
    return true;
}

bool sifc_words(Device& d, const uint32_t* px, size_t words) {
    for (size_t done = 0; done < words;) {
        const uint32_t n = static_cast<uint32_t>(words - done < kSifcChunk ? words - done : kSifcChunk);
        Pb pb(d, n + 1);
        if (!pb.ok()) return false;
        pb.hdr(k2d, k2dSifcData, n, true);
        for (uint32_t i = 0; i < n; ++i) pb.word(px[done + i]);
        done += n;
    }
    return true;
}

// Rect of 32 bpp texels into a pitch surface, ordered with the channel.
bool sifc_rect(Device& d, uint64_t vram, uint32_t pitch_px, uint32_t rows, uint32_t x, uint32_t y, uint32_t w,
               uint32_t h, const uint32_t* px) {
    if ((pitch_px * 4) & 63) {
        for (uint32_t r = 0; r < h; ++r)
            if (!sifc_row_setup(d, vram + (uint64_t{y} + r) * pitch_px * 4 + x * 4ull, kFmtBgra8, 4, w) ||
                !sifc_words(d, px + size_t{r} * w, w))
                return false;
        return true;
    }
    {
        Pb pb(d, 9 + 3 + 11);
        if (!pb.ok()) return false;
        sifc_dst(pb, vram, kFmtBgra8, pitch_px * 4, pitch_px, rows);
        pb.mthd(k2d, k2dSifcBitmap, 0, kFmtBgra8);
        pb.mthd(k2d, k2dSifcWidth, w, h, 0, 1, 0, 1, 0, x, 0, y);
    }
    return sifc_words(d, px, size_t{w} * h);
}

// 16-bit texels copied bit for bit as R16, two per data word with the first in bits 15:0.
// Odd widths go one row per transfer so no row has to start inside a data word.
bool sifc_rect16(Device& d, uint64_t vram, uint32_t pitch_px, uint32_t rows, uint32_t x, uint32_t y, uint32_t w,
                 uint32_t h, const uint16_t* px) {
    const bool narrow = (pitch_px * 2) & 63;
    const uint32_t step = (w & 1) || narrow ? 1 : h;
    for (uint32_t r = 0; r < h; r += step) {
        if (narrow) {
            if (!sifc_row_setup(d, vram + (uint64_t{y} + r) * pitch_px * 2 + x * 2ull, kFmtR16, 2, w)) return false;
        } else {
            Pb pb(d, 9 + 3 + 11);
            if (!pb.ok()) return false;
            sifc_dst(pb, vram, kFmtR16, pitch_px * 2, pitch_px, rows);
            pb.mthd(k2d, k2dSifcBitmap, 0, kFmtR16);
            pb.mthd(k2d, k2dSifcWidth, w, step, 0, 1, 0, 1, 0, x, 0, y + r);
        }
        const uint16_t* src = px + size_t{r} * w;
        const size_t n16 = size_t{w} * step, words = (n16 + 1) / 2;
        for (size_t done = 0; done < words;) {
            const uint32_t n = static_cast<uint32_t>(words - done < kSifcChunk ? words - done : kSifcChunk);
            Pb pb(d, n + 1);
            if (!pb.ok()) return false;
            pb.hdr(k2d, k2dSifcData, n, true);
            for (uint32_t i = 0; i < n; ++i) {
                const size_t k = (done + i) * 2;
                pb.word(uint32_t{src[k]} | (k + 1 < n16 ? uint32_t{src[k + 1]} << 16 : 0u));
            }
            done += n;
        }
    }
    return true;
}

} // namespace


namespace {

void gpu_idle(Device& d);

// l[] for LOCAL_WARPS_ALLOC (32) warps of THREADS_IN_WARP on every MP (Mesa nv50_tls_alloc)
uint64_t tls_bytes(const Accel& a, uint32_t thread) { return uint64_t{thread} * a.tp2 * a.mps * 32 * 32; }

// Evicts the evictable programs of a window once the GPU is done with them; false when there are none.
bool code_evict(Device& d, uint32_t s) {
    Accel& a = *d.accel;
    if (a.code_resident[s].empty()) return false;
    for (Prog* p : a.code_resident[s]) {
        wait_seq(d, p->last_use);
        a.code_heap[s].release(kCodeBias + p->off, p->bytes);
        p->bytes = 0;
    }
    a.code_resident[s].clear();
    ++a.code_epoch;
    d.log("accel3d: code window full, evicted its programs, stage ", s);
    return true;
}

// Doubles a window until bytes fit in its new tail: programs keep their offsets, the contents move along.
bool code_grow(Device& d, uint32_t s, uint32_t bytes) {
    Accel& a = *d.accel;
    const Mem old = a.code[s];
    uint64_t size = old.size;
    while (size < old.size + bytes) size <<= 1;
    if (size > kCodeMax) return false;
    Mem m = d.alloc(d.cpu_heap, size, 0x10000);
    const bool cpu = static_cast<bool>(m);
    if (!cpu) m = d.alloc(d.gpu_heap, size, 0x10000);
    if (!m) return false;
    gpu_idle(d);
    for (uint64_t i = 0; i < old.size; i += 4) d.vwr32(m.vram + i, d.vrd32(old.vram + i));
    if (d.cpu_visible(old.vram, old.size)) d.cpu_heap.release(old.vram, old.size);
    else d.gpu_heap.release(old.vram, old.size);
    a.code[s] = m;
    a.code_heap[s].release(kCodeBias + old.size, size - old.size);
    Pb pb(d, 6);
    if (!pb.ok()) return false;
    if (s == 0) pb.mthd(k3d, mVpAddress, hi(m.va()), lo(m.va())), pb.mthd(k3d, mGpAddress, hi(m.va()), lo(m.va()));
    else pb.mthd(k3d, mFpAddress, hi(m.va()), lo(m.va()));
    a.code_dirty = true;
    d.log("accel3d: code window grown to ", size, cpu ? " bytes, stage " : " bytes (not CPU mapped), stage ", s);
    return true;
}

} // namespace

void gpu_wait_idle(Device& d) { gpu_idle(d); }

// Mesa nv50_tls_realloc: a power of two per thread up to the 64 KiB the hardware addresses. Draws in flight use
// the old area, so it is released once the GPU is idle.
bool tls_reserve(Device& d, uint32_t bytes) {
    Accel& a = *d.accel;
    if (bytes <= a.tls_thread) return true;
    if (bytes > kG80LocalMax) return false;
    uint32_t t = a.tls_thread;
    while (t < bytes) t <<= 1;
    gpu_idle(d);
    const uint64_t old = a.tls.size;
    d.gpu_heap.release(a.tls.vram, old);
    Mem m = d.alloc(d.gpu_heap, tls_bytes(a, t), 0x10000);
    if (!m && a.cp_shared) { // compute shared memory in VRAM regrows on its next dispatch
        d.gpu_heap.release(a.cp_shared.vram, a.cp_shared.size);
        a.cp_shared = {}, a.cp_groups = a.cp_group_bytes = 0;
        m = d.alloc(d.gpu_heap, tls_bytes(a, t), 0x10000);
    }
    const bool grown = static_cast<bool>(m);
    if (!grown) m = d.alloc(d.gpu_heap, old, 0x10000);
    if (!m) return d.fail("accel3d: TLS area lost");
    a.tls = m;
    d.log("accel3d: TLS ", m.va(), " bytes ", m.size);
    if (grown) a.tls_thread = t;
    Pb pb(d, 8);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mLocalAddress, hi(m.va()), lo(m.va()), static_cast<uint32_t>(__builtin_ctz(a.tls_thread / 8)));
    if (a.cp_ok) cp_local(pb, a);
    if (grown) d.log("accel3d: TLS area grown to ", t, " bytes per thread");
    return grown;
}

// The GP shares the VP window (GP_ADDRESS), compute the FP window (Mesa nv50 code segment of the CP)
uint32_t code_window(S::Stage st) { return st == S::Stage::kVertex || st == S::Stage::kGeometry ? 0 : 1; }

// Programs live in per-stage windows written by the CPU; CODE_CB_FLUSH precedes the next draw. A full window
// evicts all evictable programs, which their next draw uploads again (Mesa nv50_program_upload_code); a
// program that still does not fit grows the window.
bool code_upload(Device& d, Prog& pr) {
    Accel& a = *d.accel;
    const uint32_t s = code_window(pr.stage);
    const uint32_t bytes = static_cast<uint32_t>((pr.p.code.size() * 4 + kCodeAlign - 1) & ~uint64_t{kCodeAlign - 1});
    if (!bytes || (pr.evictable && !a.code_resident[s].reserve(a.code_resident[s].size() + 1))) return false;
    uint64_t at = a.code_heap[s].alloc(bytes, kCodeAlign);
    if (!at && code_evict(d, s)) at = a.code_heap[s].alloc(bytes, kCodeAlign);
    if (!at && code_grow(d, s, bytes)) at = a.code_heap[s].alloc(bytes, kCodeAlign);
    if (!at) return false;
    pr.bytes = bytes, pr.off = static_cast<uint32_t>(at - kCodeBias);
    at = a.code[s].vram + pr.off;
    const auto* relocs = pr.p.relocs.data();
    const auto nrel = static_cast<uint32_t>(pr.p.relocs.size());
    if (pr.evictable) {
        gpu::Vec<uint32_t> w;
        if (!w.resize(pr.p.code.size())) return a.code_heap[s].release(kCodeBias + pr.off, bytes), pr.bytes = 0, false;
        __builtin_memcpy(w.data(), pr.p.code.data(), w.size() * 4);
        g80_relocate(w.data(), relocs, nrel, pr.off);
        for (size_t i = 0; i < w.size(); ++i) d.vwr32(at + i * 4, w[i]);
        (void)a.code_resident[s].push(&pr);
    } else {
        g80_relocate(pr.p.code.data(), relocs, nrel, pr.off);
        for (size_t i = 0; i < pr.p.code.size(); ++i) d.vwr32(at + i * 4, pr.p.code[i]);
        pr.p.code.clear();
    }
    a.code_dirty = true;
    return true;
}

void code_free(Device& d, Prog& pr) {
    Accel& a = *d.accel;
    if (!pr.bytes) return;
    wait_seq(d, pr.last_use);
    const uint32_t s = code_window(pr.stage);
    a.code_heap[s].release(kCodeBias + pr.off, pr.bytes);
    pr.bytes = 0;
    gpu::Vec<Prog*>& r = a.code_resident[s];
    for (size_t i = 0; i < r.size(); ++i)
        if (r[i] == &pr) {
            r[i] = r.back(), r.pop();
            break;
        }
}

// nv50_vertprog_validate / nv50_fragprog_validate
void emit_program(Pb& pb, const Prog& pr) {
    const G80Program& p = pr.p;
    if (pr.stage == S::Stage::kVertex) {
        uint32_t a0 = p.attr_en[0], a1 = p.attr_en[1];
        if (!a0 && !a1 && !p.builtin_en) a0 = 0xf; // the VP needs one enabled input to run (nv50_program.c)
        pb.mthd(k3d, mVpAttrEn, a0, a1);
        pb.mthd(k3d, mVpRegAllocResult, p.result_count ? p.result_count : 1);
        pb.mthd(k3d, mVpRegAllocTemp, p.alloc_temp);
        pb.mthd(k3d, mVpStartId, pr.off);
    } else if (pr.stage == S::Stage::kGeometry) { // nv50_gmtyprog_validate
        pb.mthd(k3d, mGpRegAllocTemp, p.alloc_temp);
        pb.mthd(k3d, mGpRegAllocResult, p.result_count ? p.result_count : 1);
        pb.mthd(k3d, mGpOutputPrimitiveType, p.gp_prim);
        pb.mthd(k3d, mGpVertexOutputCount, p.gp_vertices);
        pb.mthd(k3d, mGpStartId, pr.off);
    } else {
        pb.mthd(k3d, mFpRegAllocTemp, p.alloc_temp);
        pb.mthd(k3d, mFpResultCount, p.result_count ? p.result_count : 4);
        pb.mthd(k3d, mFpControl, p.fp_control);
        pb.mthd(k3d, mFpCtrl196c, p.fp_ctrl_196c);
        pb.mthd(k3d, mFpStartId, pr.off);
    }
}

namespace {

int vp_output(const Prog& vp, S::Sem sem, uint8_t index) {
    for (size_t i = 0; i < vp.p.outputs.size(); ++i) {
        const G80Io& o = vp.p.outputs[i];
        if (o.ir_index < vp.io.size() && vp.io[o.ir_index].sem == sem && vp.io[o.ir_index].index == index)
            return static_cast<int>(i);
    }
    return -1;
}

// nv50_vec4_map(): FP input components take the matching VP result slots; missing ones read 0 (w: 1).
uint32_t vec4_map(uint8_t* map, uint32_t mid, uint32_t lin[4], uint8_t fmask, bool linear, uint8_t vmask, uint32_t oid) {
    for (uint32_t c = 0; c < 4; ++c) {
        if (fmask & 1) {
            if (mid >= kLinkSlots) return mid;
            if (linear) lin[mid / 32] |= 1u << (mid % 32);
            if (vmask & 1) map[mid] = static_cast<uint8_t>(oid);
            else if (c == 3) map[mid] |= 1;
            ++mid;
        }
        oid += vmask & 1;
        fmask >>= 1;
        vmask >>= 1;
    }
    return mid;
}

} // namespace

// Stream output layout (Mesa nv50_program_create_strmout_state): one interleaved buffer, or separate buffers
// whose component ranges start at multiples of 4 in the STRMOUT_MAP offset space.
bool so_layout(const gpu::pipe::StreamOut& so, SoLayout& l) {
    l = {};
    if (!so.nbuf) return true;
    if (so.nbuf > abi::kPipeMaxStreamBuffers) return false;
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const gpu::pipe::StreamDecl& d = so.decl[i];
        if (d.buffer >= so.nbuf || (d.offset & 3) || !d.count || d.first + d.count > 4) return false;
        const uint32_t end = d.offset / 4u + d.count;
        if (end > l.num[d.buffer]) l.num[d.buffer] = end;
    }
    if (so.nbuf == 1) {
        if ((so.buf[0].stride & 3) || so.buf[0].stride >= 0x800 || l.num[0] * 4 > so.buf[0].stride || l.num[0] > 64)
            return false;
        l.ctrl = 1 | so.buf[0].stride << 8;
        l.size = l.num[0];
        return true;
    }
    for (uint32_t b = 0; b < so.nbuf; ++b) {
        if (so.buf[b].stride != l.num[b] * 4 || l.num[b] > 64) return false;
        l.base[b] = b ? (l.base[b - 1] + l.num[b - 1] + 3) & ~3u : 0;
    }
    l.size = l.base[so.nbuf - 1] + l.num[so.nbuf - 1];
    l.ctrl = so.nbuf << 4;
    return l.size <= 0x80;
}

namespace {

// nv50_vp_gp_mapping(): the GP input components in slot order take the VP results; missing ones read 0 (w: 1).
// False if a result is at or above the constants 0x40 / 0x41 or the map exceeds kLinkSlots.
bool gp_input_map(const Prog& vp, const Prog& gp, uint8_t* map, uint32_t& m) {
    m = 0;
    for (const G80Io& in : gp.p.inputs) {
        if (in.ir_index >= gp.gp_in.size()) return false;
        const S::Io& io = gp.gp_in[in.ir_index];
        const int o = vp_output(vp, io.sem, io.index);
        const uint8_t vmask = o >= 0 ? vp.p.outputs[o].mask : 0;
        uint32_t oid = o >= 0 ? vp.p.outputs[o].slot : 0;
        for (uint32_t c = 0; c < 4; ++c) {
            if (in.mask >> c & 1) {
                if (m >= kLinkSlots || ((vmask >> c & 1) && oid >= 0x40)) return false;
                map[m++] = static_cast<uint8_t>(vmask >> c & 1 ? oid : c == 3 ? 0x41 : 0x40);
            }
            oid += vmask >> c & 1;
        }
    }
    if (!m) map[m++] = 0;
    return true;
}

} // namespace

bool gp_linkage_ok(const Prog& vp, const Prog& gp) {
    uint8_t map[kLinkSlots];
    uint32_t m;
    return gp_input_map(vp, gp, map, m);
}

uint32_t emit_linkage(Pb* pb_, const Prog& vs, const Prog& fp, uint32_t rs_flags, uint32_t clip_enable,
                      const gpu::pipe::StreamOut* so, const Prog* gp) {
    const Prog& vp = gp ? *gp : vs; // the last vertex stage feeds the rasterizer
    const uint8_t undef = gp ? 0x80 : 0x40; // GP results reach 0x7f
    const bool two_side = rs_flags & abi::kPipeRsTwoSide;
    uint8_t map[kLinkSlots];
    uint32_t pntc[8] = {};
    uint32_t lin[4] = {};
    uint32_t primid = 0, layerid = 0, viewportid = 0;
    for (uint8_t& b : map) b = undef;
    const int hpos = vp_output(vp, S::Sem::kPosition, 0);
    uint32_t m = vec4_map(map, 0, lin, 0xf, false, hpos >= 0 ? vp.p.outputs[hpos].mask : 0,
                          hpos >= 0 ? vp.p.outputs[hpos].slot : 0);
    // Only enabled clip distances (Mesa links gl_ClipVertex planes per enable): with the eight distances of
    // a clip vertex linked and none enabled, the G86 MP stalls once the fragment program samples a texture
    uint32_t clip_nr = 0;
    for (uint32_t c = 0; c < 8; ++c)
        if (vp.p.clip_mask & clip_enable & (1u << c)) clip_nr = c + 1;
    for (uint32_t c = 0; c < clip_nr && m < kLinkSlots; ++c) {
        const int o = vp_output(vp, S::Sem::kClipDist, static_cast<uint8_t>(c / 4));
        map[m++] = static_cast<uint8_t>(o >= 0 ? vp.p.outputs[o].slot + c % 4 : undef);
    }
    // cull distances in the hardware distances after them, CULL in CLIP_DISTANCE_MODE (nv50_program.c)
    for (uint32_t c = 0; c < 8; ++c) {
        if (!(vp.p.cull_mask >> c & 1)) continue;
        if (clip_nr >= 8 || m >= kLinkSlots) return 0;
        const int o = vp_output(vp, S::Sem::kCullDist, static_cast<uint8_t>(c / 4));
        const uint8_t om = o >= 0 ? vp.p.outputs[o].mask : 0;
        map[m++] = static_cast<uint8_t>(o >= 0 ? vp.p.outputs[o].slot + __builtin_popcount(om & ((1u << (c % 4)) - 1)) : undef);
        ++clip_nr;
    }
    // Two-sided: the back colours precede the front block at BFC0 (nv50_fp_linkage_validate)
    const uint32_t bfc = m;
    for (size_t i = 0; two_side && i < fp.p.inputs.size(); ++i) {
        const G80Io& in = fp.p.inputs[i];
        if (in.ir_index >= fp.io.size() || fp.io[in.ir_index].sem != S::Sem::kColor) break;
        const uint8_t idx = fp.io[in.ir_index].index;
        int o = vp_output(vp, S::Sem::kBackColor, idx);
        if (o < 0) o = vp_output(vp, S::Sem::kColor, idx);
        m = vec4_map(map, m, lin, in.mask, in.linear, o >= 0 ? vp.p.outputs[o].mask : 0,
                     o >= 0 ? vp.p.outputs[o].slot : 0);
    }
    const uint32_t start = m;
    uint32_t colr_nr = 0;
    bool colors_first = true;
    for (size_t i = 0; i < fp.p.inputs.size(); ++i) {
        const G80Io& in = fp.p.inputs[i];
        if (in.ir_index >= fp.io.size()) continue;
        const S::Io& io = fp.io[in.ir_index];
        if (io.sem == S::Sem::kColor && colors_first) colr_nr += __builtin_popcount(in.mask);
        else colors_first = false;
        // Point sprites replace PointCoord s and t by the rasterizer's coordinates (nv50_sprite_coords_validate)
        if (io.sem == S::Sem::kPointCoord && (rs_flags & abi::kPipeRsPointSprite)) {
            uint32_t k = m;
            for (uint32_t c = 0; c < 4; ++c)
                if ((in.mask >> c & 1) && k < 64) pntc[k / 8] |= (c + 1) << (k % 8 * 4), ++k;
        }
        if (io.sem == S::Sem::kPrimitiveId) primid = m;
        if (io.sem == S::Sem::kLayer) layerid = m;
        if (io.sem == S::Sem::kViewport) viewportid = m;
        const int o = vp_output(vp, io.sem, io.index);
        m = vec4_map(map, m, lin, in.mask, in.linear, o >= 0 ? vp.p.outputs[o].mask : 0,
                     o >= 0 ? vp.p.outputs[o].slot : 0);
    }
    // The layer a GP writes selects the target layer, read by the FP or not
    const int layer = gp ? vp_output(vp, S::Sem::kLayer, 0) : -1;
    if (layer >= 0 && !layerid && m < kLinkSlots) layerid = m, map[m++] = vp.p.outputs[layer].slot;
    // and the viewport index the viewport transform, scissor and depth range (nv50_fp_linkage_validate)
    const int vport = gp ? vp_output(vp, S::Sem::kViewport, 0) : -1;
    if (vport >= 0 && !viewportid && m < kLinkSlots) viewportid = m, map[m++] = vp.p.outputs[vport].slot;
    uint32_t psiz = 0;
    if (vp.p.point_size && m < kLinkSlots) {
        const int o = vp_output(vp, S::Sem::kPointSize, 0);
        // PTSZ_EN only for kPipeRsProgPointSize; otherwise POINT_SIZE applies (nv50_validate_derived_rs)
        if (o >= 0)
            psiz = m << 4 | ((rs_flags & abi::kPipeRsProgPointSize) ? 1u : 0u), map[m++] = static_cast<uint8_t>(vp.p.outputs[o].slot);
    }
    if (!m) map[m++] = undef;
    // Captured components take the result map slot of their output, or one appended after the linked ones
    uint8_t smap[kLinkSlots] = {};
    SoLayout sl;
    if (so && so->nbuf) {
        if (!so_layout(*so, sl)) return 0;
        for (uint32_t i = 0; i < so->ndecl; ++i) {
            const gpu::pipe::StreamDecl& sd = so->decl[i];
            const int o = vp_output(vp, sd.sem, sd.index);
            for (uint32_t k = 0; k < sd.count; ++k) {
                const uint32_t comp = sd.first + k, off = sl.base[sd.buffer] + sd.offset / 4u + k;
                uint8_t r = undef;
                if (o >= 0 && (vp.p.outputs[o].mask >> comp & 1))
                    r = static_cast<uint8_t>(vp.p.outputs[o].slot + __builtin_popcount(vp.p.outputs[o].mask & ((1u << comp) - 1)));
                uint32_t c = 0;
                while (c < m && (map[c] != r || smap[c])) ++c;
                if (c == m) {
                    if (m >= kLinkSlots) return 0;
                    map[m++] = r;
                }
                smap[c] = static_cast<uint8_t>(0x80 | off);
            }
        }
    }
    uint8_t vmap[kLinkSlots] = {}; // the method words carry the padding bytes, as Mesa memsets them
    uint32_t vm = 0;
    if (gp && !gp_input_map(vs, *gp, vmap, vm)) return 0;
    if (!pb_) return m;
    const uint32_t n = (m + 3) / 4;
    Pb& pb = *pb_;
    auto words = [&](const uint8_t* b, uint32_t k) {
        for (uint32_t i = 0; i < (k + 3) / 4; ++i)
            pb.word(uint32_t{b[i * 4]} | uint32_t{b[i * 4 + 1]} << 8 | uint32_t{b[i * 4 + 2]} << 16 | uint32_t{b[i * 4 + 3]} << 24);
    };
    if (gp) { // nv50_gp_linkage_validate, then the GP side of nv50_fp_linkage_validate
        pb.mthd(k3d, mBuiltinAttrEn, vs.p.builtin_en | gp->p.builtin_en);
        pb.mthd(k3d, mSemanticPrimId, 0); // the FP reads the id the GP writes
        pb.mthd(k3d, mVpResultMapSize, vm);
        pb.hdr(k3d, mVpResultMap, (vm + 3) / 4);
        words(vmap, vm);
        pb.mthd(k3d, mGpResultMapSize, m);
        pb.hdr(k3d, mGpResultMap, n);
    } else {
        pb.mthd(k3d, mBuiltinAttrEn, vp.p.builtin_en | fp.p.builtin_en);
        pb.mthd(k3d, mSemanticPrimId, primid);
        pb.mthd(k3d, mVpResultMapSize, m);
        pb.hdr(k3d, mVpResultMap, n);
    }
    words(map, m);
    // FFC0 == BFC0 keeps two-sided colour selection off
    pb.mthd(k3d, mGpViewportIdEnable, vport >= 0 ? 1u : 0u, start | bfc << 8 | colr_nr << 16, clip_nr << 8 | 4, layerid, psiz);
    pb.mthd(k3d, mSemanticViewport, viewportid);
    pb.mthd(k3d, mLayer, layer >= 0 ? 1u << 16 : 0u);
    pb.mthd(k3d, mFpInterpolant, fp.p.interp_ctrl | start << 8);
    pb.mthd(k3d, mNoPerspective, lin[0], lin[1], lin[2], lin[3]);
    pb.mthd(k3d, mGpEnable, gp ? 1u : 0u);
    pb.hdr(k3d, mPointCoordReplaceMap, 8);
    for (uint32_t w : pntc) pb.word(w);
    if (so && so->nbuf) {
        pb.hdr(k3d, mStrmoutMap, n);
        for (uint32_t i = 0; i < n; ++i)
            pb.word(uint32_t{smap[i * 4]} | uint32_t{smap[i * 4 + 1]} << 8 | uint32_t{smap[i * 4 + 2]} << 16 |
                    uint32_t{smap[i * 4 + 3]} << 24);
    }
    return m;
}

namespace {

void rt_pitch(Pb& pb, uint64_t vram, uint32_t pitch_bytes, uint32_t w, uint32_t h) {
    const uint64_t va = kVmBase + vram;
    pb.mthd(k3d, mRtControl, kRtControl1);
    pb.mthd(k3d, mRtAddress, hi(va), lo(va), kFmtBgra8, 0, 0);
    pb.mthd(k3d, mRtHoriz, 0x80000000u | pitch_bytes, h); // LINEAR
    pb.mthd(k3d, mRtArrayMode, 0);
    pb.mthd(k3d, mScreenScissor, w << 16, h << 16);
    pb.mthd(k3d, mVpHoriz, w << 16, h << 16);
}
constexpr uint32_t kRtWords = 19;

// Block-linear colour target, tile mode 0 (nv50_validate_fb tiled branch).
void rt_block(Pb& pb, const CSurf& c) {
    const uint64_t va = kVmColorBase + c.mem.vram;
    pb.mthd(k3d, mRtControl, kRtControl1);
    pb.mthd(k3d, mRtAddress, hi(va), lo(va), kFmtBgra8, 0, 0);
    pb.mthd(k3d, mRtHoriz, c.w, c.h);
    pb.mthd(k3d, mRtArrayMode, 1);
    pb.mthd(k3d, mScreenScissor, c.w << 16, c.h << 16);
    pb.mthd(k3d, mVpHoriz, c.w << 16, c.h << 16);
}

} // namespace

void surf2d(Pb& pb, uint32_t mthd, const Surf2d& s) {
    if (s.block) {
        pb.mthd(k2d, mthd, s.fmt, 0, s.tile, 1, 0);
        pb.mthd(k2d, mthd + 0x18, s.w, s.h, hi(s.va), lo(s.va));
    } else {
        pb.mthd(k2d, mthd, s.fmt, 1);
        pb.mthd(k2d, mthd + 0x14, s.pitch, s.w, s.h, hi(s.va), lo(s.va));
    }
}

namespace {

// Unscaled 2D copy ordered after previous 3D work and before later 3D work (GRAPH_SERIALIZE on both).
void copy2d(Pb& pb, const Surf2d& dst, const Surf2d& src, uint32_t w, uint32_t h) {
    pb.mthd(k3d, mSerialize, 0);
    surf2d(pb, k2dDstFormat, dst);
    surf2d(pb, k2dDstFormat + 0x30, src);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k2d, 0x088c, 0); // BLIT_CONTROL: point sampling
    pb.mthd(k2d, 0x08b0, 0, 0, w, h, 0, 1, 0, 1, 0, 0, 0, 0);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k3d, mSerialize, 0);
}

// One row from x = src_x of src to x = 0 of dst, ordered like copy2d.
void copy_row(Pb& pb, const Surf2d& dst, const Surf2d& src, uint32_t src_x, uint32_t w) {
    pb.mthd(k3d, mSerialize, 0);
    surf2d(pb, k2dDstFormat, dst);
    surf2d(pb, k2dDstFormat + 0x30, src);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k2d, 0x088c, 0);
    pb.mthd(k2d, 0x08b0, 0, 0, w, 1, 0, 1, 0, 1, 0, src_x, 0, 0);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k3d, mSerialize, 0);
}

// w x h pixels from (sx, sy) of src to (dx, dy) of dst, ordered like copy2d.
} // namespace

void copy_rect(Pb& pb, const Surf2d& dst, const Surf2d& src, uint32_t dx, uint32_t dy, uint32_t sx, uint32_t sy,
               uint32_t w, uint32_t h) {
    pb.mthd(k3d, mSerialize, 0);
    surf2d(pb, k2dDstFormat, dst);
    surf2d(pb, k2dDstFormat + 0x30, src);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k2d, 0x088c, 0);
    pb.mthd(k2d, 0x08b0, dx, dy, w, h, 0, 1, 0, 1, 0, sx, 0, sy);
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k3d, mSerialize, 0);
}

namespace {

constexpr uint32_t kFmtRgba32f = 0xc0; // G80_SURFACE_FORMAT_RGBA32_FLOAT
uint32_t units(const CSurf& c) { return c.b128 ? 4 : 1; } // 4-byte texels per copy texel
Surf2d pitch_of(const CSurf& c, uint32_t l = 0) {
    return {kVmBase + c.key + l * c.src_stride, c.pitch, c.w / units(c), c.h, false, c.b128 ? kFmtRgba32f : kFmtBgra8};
}
Surf2d block_of(const CSurf& c, uint32_t l = 0) {
    return {csurf_va(c) + l * c.layer_bytes, 0, c.w / units(c), c.h, true, c.b128 ? kFmtRgba32f : kFmtBgra8};
}

// 2D pitch surfaces need 64-byte pitches and 256-byte bases: other targets copy row by row (as zeta_copy)
bool pitch_aligned(const CSurf& c) {
    return !(c.pitch & 63) && !(c.key & 0xff) && (c.layers == 1 || !(c.src_stride & 0xff));
}

// Rows the 2D engine cannot address in copy texels (pitches of 1- and 2-byte texels, 16-byte texels off their
// size) copy on M2MF, which takes byte offsets and pitches and rounds the tiled width up to GOBs
// (Mesa nv50_m2mf_transfer_rect)
bool csurf_m2mf(const CSurf& c) {
    const uint32_t tb = 4 * units(c) - 1;
    return (c.pitch & tb) || (c.key & tb) || (c.layers > 1 && (c.src_stride & tb));
}

bool csurf_copy_layer(Device& d, const CSurf& c, bool to_pitch, uint32_t l) {
    if (csurf_m2mf(c)) {
        Pb pb(d, m2mf_tiled_words(c.h));
        if (!pb.ok()) return false;
        const uint32_t row = c.w * 4 < c.pitch ? c.w * 4 : c.pitch;
        m2mf_tiled(pb, csurf_va(c) + l * c.layer_bytes, c.w * 4, c.h, 0, 0, kVmBase + c.key + l * c.src_stride,
                   c.pitch, row, c.h, to_pitch);
        return true;
    }
    if (pitch_aligned(c)) {
        Pb pb(d, kCopyWords);
        if (!pb.ok()) return false;
        const uint32_t cw = c.w / units(c);
        to_pitch ? copy2d(pb, pitch_of(c, l), block_of(c, l), cw, c.h) : copy2d(pb, block_of(c, l), pitch_of(c, l), cw, c.h);
        return true;
    }
    const Surf2d blk = block_of(c, l);
    const uint32_t tb = 4 * units(c), cw = c.w / units(c);
    for (uint32_t y = 0; y < c.h; ++y) {
        const uint64_t row = c.key + l * c.src_stride + uint64_t{y} * c.pitch, base = row & ~uint64_t{0xff};
        const uint32_t x = static_cast<uint32_t>(row - base) / tb, w = x + cw;
        const Surf2d line{kVmBase + base, (w * tb + 63) & ~63u, w, 1, false, blk.fmt};
        Pb pb(d, kCopyWords);
        if (!pb.ok()) return false;
        to_pitch ? copy_rect(pb, line, blk, x, 0, 0, y, cw, 1) : copy_rect(pb, blk, line, 0, y, x, 0, cw, 1);
    }
    return true;
}

bool csurf_copy(Device& d, const CSurf& c, bool to_pitch) {
    for (uint32_t l = 0; l < c.layers; ++l)
        if (!csurf_copy_layer(d, c, to_pitch, l)) return false;
    return true;
}

bool resolve_one(Device& d, CSurf& c) {
    if (!c.active) return true;
    if (!csurf_copy(d, c, true)) return false;
    ++d.chan.res_c, d.chan.res_c_bytes += csurf_span(c);
    pad_dirty(d, c.key, csurf_span(c));
    c.active = false;
    c.clean = true;
    c.last_use = next_seq(d);
    return true;
}

// The display reads this colour copy directly (block-linear flip).
bool scanned(const Device& d, const CSurf& c) { return d.disp && d.disp->blocks && d.disp->surf == c.mem.vram; }

// Moves the display back to the pitch surface, brought up to date first.
void unscan(Device& d, CSurf& c) {
    if (!scanned(d, c)) return;
    (void)resolve_one(d, c);
    wait_seq(d, c.last_use);
    if (!nv::disp_flip(d, c.key, 0, false)) d.log("accel3d: display stays on the colour copy at ", c.mem.vram);
}

// Drops the oldest entry not used by work queued since the last fence (the draw being set up may hold it).
template <class T> bool drop_oldest(Device& d, gpu::Vec<T>& v) {
    for (size_t i = 0; i < v.size(); ++i) {
        if (v[i].last_use == next_seq(d)) continue;
        wait_seq(d, v[i].last_use);
        d.gpu_heap.release(v[i].mem.vram, v[i].mem.size);
        for (size_t k = i + 1; k < v.size(); ++k) v[k - 1] = v[k];
        v.pop();
        return true;
    }
    return false;
}

bool pad_drop_oldest(Device& d) { return drop_oldest(d, d.accel->pads) || drop_oldest(d, d.accel->mips); }

void csurf_release(Device& d, CSurf& c) {
    unscan(d, c);
    (void)resolve_one(d, c);
    wait_seq(d, c.last_use);
    d.gpu_heap.release(c.mem.vram, c.mem.size);
    c.mem = {};
}

} // namespace

void pad_dirty(Device& d, uint64_t vram, uint64_t bytes) {
    Accel* a = d.accel;
    if (!a) return;
    for (TexPad& p : a->pads)
        if (!bytes || (p.key < vram + bytes && vram < p.key + uint64_t{p.w} * p.bpp * p.h)) p.valid = false;
    for (TexMip& m : a->mips)
        if (!bytes || (m.key < vram + bytes && vram < m.key + m.span)) m.valid = false;
}

// The pitch range is about to change behind the colour copies (CPU access, 2D engine).
void csurf_dirty(Device& d, uint64_t vram, uint64_t bytes) {
    Accel* a = d.accel;
    if (!a) return;
    pad_dirty(d, vram, bytes);
    pipe_texels(d, vram, bytes);
    for (size_t i = 0; i < a->cs.size(); ++i) {
        CSurf& c = a->cs[i];
        if (bytes && (c.key >= vram + bytes || vram >= c.key + csurf_span(c))) continue;
        unscan(d, c); // pitch writes must be what the display shows
        c.clean = false;
    }
}

CSurf* csurf_find(Accel& a, uint64_t key, uint32_t pitch) {
    for (size_t i = 0; i < a.cs.size(); ++i)
        if (a.cs[i].key == key && a.cs[i].pitch == pitch) return &a.cs[i];
    return nullptr;
}

// The colour copy of a pitch target, made current (`fill`: the caller overwrites it completely).
// A layered copy serves single-layer use of its layer 0, which lies at its base.
CSurf* csurf_acquire(Device& d, uint64_t key, uint32_t pitch, uint32_t w, uint32_t h, bool fill, bool b128,
                     uint32_t layers, uint64_t src_stride) {
    Accel& a = *d.accel;
    CSurf* c = csurf_find(a, key, pitch);
    if (b128 && (w & 3)) return nullptr; // whole RGBA32_FLOAT texels
    if (c && (c->w != w || c->h != h || c->b128 != b128 || c->layers < layers ||
              (layers > 1 && c->src_stride != src_stride))) {
        csurf_release(d, *c);
        *c = a.cs[a.cs.size() - 1];
        a.cs.pop();
        c = nullptr;
    }
    if (!c) {
        // Targets overlapping the new one are resolved and dropped first.
        for (size_t i = 0; i < a.cs.size();) {
            CSurf& o = a.cs[i];
            if (o.key < key + src_stride * (layers - 1) + uint64_t{pitch} * h && key < o.key + csurf_span(o)) {
                csurf_release(d, o);
                a.cs[i] = a.cs[a.cs.size() - 1];
                a.cs.pop();
            } else {
                ++i;
            }
        }
        CSurf n;
        n.key = key, n.pitch = pitch, n.w = w, n.h = h, n.b128 = b128;
        n.layers = layers, n.src_stride = layers > 1 ? src_stride : 0;
        n.layer_bytes = uint64_t{(w + 15) & ~15u} * ((h + 3) & ~3u) * 4; // whole GOBs (NV50_TILE_SIZE(0))
        const uint64_t bytes = n.layer_bytes * layers;
        while (!(n.mem = d.alloc(d.gpu_heap, bytes, 0x10000))) {
            if (pad_drop_oldest(d)) continue;
            if (!a.cs.size()) return nullptr; // depth shadows hold live data: only colour copies are dropped
            csurf_release(d, a.cs[0]);
            for (size_t i = 1; i < a.cs.size(); ++i) a.cs[i - 1] = a.cs[i];
            a.cs.pop();
        }
        if (!a.cs.push(n)) {
            d.gpu_heap.release(n.mem.vram, n.mem.size);
            return nullptr;
        }
        c = &a.cs[a.cs.size() - 1];
    }
    if (!c->active && !c->clean && !fill && !csurf_copy(d, *c, false)) return nullptr;
    c->active = true;
    c->clean = false;
    c->last_use = next_seq(d);
    return c;
}

bool csurf_unwide(Device& d, CSurf*& c) {
    if (!c || !c->b128) return true;
    const bool ok = resolve_one(d, *c);
    c = nullptr;
    return ok;
}

namespace {

// ---- depth surfaces ----

uint32_t align_up(uint32_t v, uint32_t a) { return (v + a - 1) & ~(a - 1); }

// Raw 32-bit 2D copies between the pitch BO and the zeta copy (Mesa nv50_2d_format: 4-byte formats copy as
// colour, 8-byte depth as two texels); the storage type of the zeta view keeps the layout the 3D engine expects.
uint32_t texels(const ZSurf& z, uint32_t px) { return px * zeta_bpp(z) / 4; }
Surf2d bo_of(const ZSurf& z) { return {kVmBase + z.key, z.pitch_px * zeta_bpp(z), texels(z, z.pitch_px), z.height, false}; }
Surf2d zeta_of(const ZSurf& z) { return {zeta_view(z.fmt) + z.vram, 0, texels(z, z.width_al), z.height_al, true}; }

// Copies between the depth BO and its zeta copy. 2D pitch surfaces need 64-byte pitches and 256-byte bases
// (DATA_ERROR otherwise, Mesa nv50 aligns linear pitches to 64): other BOs copy row by row, each row as a
// one-row surface at the 256-byte boundary below it.
bool zeta_copy_layer(Device& d, const ZSurf& z, bool to_bo, uint32_t l) {
    Surf2d bo = bo_of(z), zeta = zeta_of(z);
    const uint64_t key = z.key + l * z.src_stride;
    bo.va += l * z.src_stride, zeta.va += l * z.layer_bytes;
    if (zeta_m2mf(z.fmt)) {
        const uint32_t bpp = zeta_bpp(z);
        Pb pb(d, m2mf_tiled_words(z.height));
        if (!pb.ok()) return false;
        m2mf_tiled(pb, zeta.va, z.width_al * bpp, z.height_al, 0, 0, bo.va, bo.pitch, z.pitch_px * bpp, z.height, to_bo);
        return true;
    }
    if (!(bo.pitch & 63) && !(key & 0xff)) {
        Pb pb(d, kCopyWords);
        if (!pb.ok()) return false;
        to_bo ? copy2d(pb, bo, zeta, bo.w, z.height) : copy2d(pb, zeta, bo, bo.w, z.height);
        return true;
    }
    for (uint32_t y = 0; y < z.height; ++y) {
        const uint64_t row = key + uint64_t{y} * bo.pitch, base = row & ~uint64_t{0xff};
        const uint32_t x = static_cast<uint32_t>(row - base) / 4, w = x + bo.w;
        const Surf2d line{kVmBase + base, align_up(w * 4, 64), w, 1, false};
        Pb pb(d, kCopyWords);
        if (!pb.ok()) return false;
        to_bo ? copy_rect(pb, line, zeta, x, 0, 0, y, bo.w, 1) : copy_rect(pb, zeta, line, 0, y, x, 0, bo.w, 1);
    }
    return true;
}

bool zeta_copy(Device& d, const ZSurf& z, bool to_bo) {
    for (uint32_t l = 0; l < z.layers; ++l)
        if (!zeta_copy_layer(d, z, to_bo, l)) return false;
    return true;
}

bool zeta_resolve_one(Device& d, ZSurf& z) {
    if (!z.active) return true;
    if (!zeta_copy(d, z, true)) return false;
    ++d.chan.res_z, d.chan.res_z_bytes += zeta_span(z);
    pad_dirty(d, z.key, zeta_span(z));
    z.active = false;
    z.last_use = next_seq(d);
    return true;
}

void zeta_release(Device& d, ZSurf& z) {
    (void)zeta_resolve_one(d, z);
    wait_seq(d, z.last_use);
    d.gpu_heap.release(z.shadow.vram, z.shadow.size);
    z.shadow = {};
}

} // namespace

ZSurf* zeta_find(Accel& a, uint64_t key) {
    for (size_t i = 0; i < a.zs.size(); ++i)
        if (a.zs[i].key == key) return &a.zs[i];
    return nullptr;
}

namespace {

// Frees the oldest driver copy, colour copies first. ZSurf/CSurf pointers die.
bool evict_oldest(Device& d) {
    Accel& a = *d.accel;
    if (pad_drop_oldest(d)) return true;
    if (a.cs.size()) {
        csurf_release(d, a.cs[0]);
        for (size_t i = 1; i < a.cs.size(); ++i) a.cs[i - 1] = a.cs[i];
        a.cs.pop();
        return true;
    }
    if (!a.zs.size()) return false;
    zeta_release(d, a.zs[0]);
    for (size_t i = 1; i < a.zs.size(); ++i) a.zs[i - 1] = a.zs[i];
    a.zs.pop();
    return true;
}

} // namespace

// The zeta copy of a Z24S8 or Z32F BO of pitch_px x height, made current (`fill`: the caller overwrites it
// completely).
ZSurf* zeta_acquire(Device& d, uint64_t key, uint32_t pitch_px, uint32_t height, bool fill, uint8_t fmt, uint32_t layers,
                    uint64_t src_stride) {
    Accel& a = *d.accel;
    ZSurf* z = zeta_find(a, key);
    if (z && (z->pitch_px != pitch_px || z->height != height || z->fmt != fmt || z->layers != layers ||
              (layers > 1 && z->src_stride != src_stride))) {
        zeta_release(d, *z);
        *z = a.zs[a.zs.size() - 1];
        a.zs.pop();
        z = nullptr;
    }
    if (!z) {
        ZSurf n;
        n.key = key, n.pitch_px = pitch_px, n.height = height, n.fmt = fmt;
        n.layers = layers, n.src_stride = layers > 1 ? src_stride : 0;
        // copies of other layers in the range are brought back and dropped first
        for (size_t i = 0; i < a.zs.size();) {
            ZSurf& o = a.zs[i];
            if (o.key < key + zeta_span(n) && key < o.key + zeta_span(o)) {
                zeta_release(d, o);
                a.zs[i] = a.zs[a.zs.size() - 1];
                a.zs.pop();
            } else {
                ++i;
            }
        }
        n.width_al = align_up(pitch_px, 64 / zeta_bpp(n)); // GOB: 64 bytes x 4 rows
        n.height_al = align_up(height, 4);
        n.layer_bytes = layers > 1 ? uint64_t{n.width_al} * n.height_al * zeta_bpp(n) : 0;
        const uint64_t bytes = uint64_t{n.width_al} * n.height_al * zeta_bpp(n) * layers;
        while (!(n.shadow = d.alloc(d.gpu_heap, bytes, 0x10000)))
            if (!evict_oldest(d)) return nullptr;
        n.vram = n.shadow.vram;
        if (!a.zs.push(n)) {
            d.gpu_heap.release(n.shadow.vram, n.shadow.size);
            return nullptr;
        }
        z = &a.zs[a.zs.size() - 1];
    }
    if (!z->active && !fill && !zeta_copy(d, *z, false)) return nullptr;
    z->active = true;
    z->last_use = next_seq(d);
    return z;
}

// Contents are never tested or written: depth and stencil stay disabled without a depth surface (emit_ds).
ZSurf* zeta_count(Device& d, uint32_t pitch_px, uint32_t height, uint32_t layers) {
    ZSurf& z = d.accel->zcount;
    if (z.shadow.size && z.pitch_px == pitch_px && z.height == height && z.layers == layers) return &z;
    if (z.shadow.size) {
        wait_seq(d, z.last_use);
        d.gpu_heap.release(z.shadow.vram, z.shadow.size);
        z.shadow = {};
    }
    z.pitch_px = pitch_px, z.height = height;
    z.width_al = align_up(pitch_px, 16), z.height_al = align_up(height, 4);
    z.layers = layers, z.layer_bytes = layers > 1 ? uint64_t{z.width_al} * z.height_al * 4 : 0;
    const uint64_t bytes = uint64_t{z.width_al} * z.height_al * 4 * layers;
    while (!(z.shadow = d.alloc(d.gpu_heap, bytes, 0x10000)))
        if (!evict_oldest(d)) return nullptr;
    z.vram = z.shadow.vram;
    return &z;
}

namespace {

// Depth-only clear; RT 0 must not be pitch or zeta stays disabled.
void emit_zclear(Pb& pb, const ZSurf* z, uint32_t w, uint32_t h, float depth, uint32_t stencil, uint32_t mode) {
    pb.mthd(k3d, mRtControl, 0x0fac6880u); // no colour targets
    pb.mthd(k3d, mRtHoriz, w, h);
    pb.mthd(k3d, mScreenScissor, w << 16, h << 16);
    pb.mthd(k3d, mVpHoriz, w << 16, h << 16);
    zeta_bind(pb, z);
    pb.mthd(k3d, mDepthWrite, 1);
    pb.mthd(k3d, mStencilFrontRef + 4, 0xff); // STENCIL_FRONT_MASK (write mask)
    pb.mthd(k3d, mClearDepth, fu(depth));
    pb.mthd(k3d, mClearStencil, stencil & 0xff);
    pb.mthd(k3d, mClearBuffers, mode);
}
constexpr uint32_t kZclearWords = 19 + kZetaWords;

// gpu-srv clears whole depth BOs (w x h = the BO); Z16 BOs stay in software (no Z16 zeta before GT200).
bool hw_clear_z24s8(FbDev* self, uint32_t off, uint32_t pitch_px, uint32_t w, uint32_t h, uint32_t z24s8,
                    uint32_t mask) {
    Device& d = dev(self);
    const uint32_t mode = ((mask & 1) ? 1u : 0u) | ((mask & 2) ? 2u : 0u);
    if (!mode) return true;
    uint64_t key;
    batch_flush(d);
    if (!rect_ok(pitch_px, 0, 0, w, h) || w != pitch_px || !to_vram(d, off, uint64_t{pitch_px} * h * 4, key))
        return false;
    ZSurf* z = zeta_acquire(d, key, pitch_px, h, mode == 3);
    if (!z) return false;
    Pb pb(d, kZclearWords + kPipeLeaveWords);
    if (!pb.ok()) return false;
    take_3d(d, pb);
    emit_zclear(pb, z, z->width_al, z->height_al, static_cast<float>(z24s8 & 0xffffff) / 16777215.0f, z24s8 >> 24,
                mode);
    z->last_use = next_seq(d);
    return true;
}

// ---- state hooks: a pending Gouraud batch is drawn before state changes ----

void hw_set_3d_state(FbDev* self, uint32_t flags, uint32_t sx, uint32_t sy, uint32_t sw, uint32_t sh) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    if (a.flags != flags || a.sc_x != sx || a.sc_y != sy || a.sc_w != sw || a.sc_h != sh) batch_flush(d);
    a.flags = flags, a.sc_x = sx, a.sc_y = sy, a.sc_w = sw, a.sc_h = sh;
}

void hw_set_alpha_func(FbDev* self, uint32_t func, uint8_t ref) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    if (a.alpha_func != func || a.alpha_ref != ref) batch_flush(d);
    a.alpha_func = func, a.alpha_ref = ref;
}

void hw_set_fog(FbDev* self, bool enabled, uint32_t rgb) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    if (a.fog != enabled || a.fog_rgb != rgb) batch_flush(d);
    a.fog = enabled, a.fog_rgb = rgb;
}

void hw_set_stencil(FbDev* self, uint32_t func, uint8_t ref, uint8_t mask, uint8_t wmask, uint32_t sfail,
                    uint32_t zfail, uint32_t zpass) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    batch_flush(d);
    a.st_func = func, a.st_ref = ref, a.st_mask = mask, a.st_wmask = wmask;
    a.st_sfail = sfail, a.st_zfail = zfail, a.st_zpass = zpass;
}

void hw_set_z_format(FbDev* self, bool z24s8) {
    Device& d = dev(self);
    if (d.accel->z24s8 != z24s8) batch_flush(d);
    d.accel->z24s8 = z24s8;
}

void hw_set_tex_meta(FbDev* self, uint32_t unit, uint8_t fmt, uint8_t levels, const uint32_t* mip_off) {
    Accel& a = *dev(self).accel;
    if (unit >= 2) return;
    a.tex_fmt[unit] = fmt;
    a.tex_levels[unit] = mip_off && levels > 1 ? (levels < abi::kMaxTexLevels ? levels : abi::kMaxTexLevels) : 1;
    for (uint32_t l = 1; l < a.tex_levels[unit]; ++l) a.tex_mip_off[unit][l - 1] = mip_off[l - 1];
}

// ---- draws ----

uint32_t tex_bpp(uint8_t fmt) { return fmt ? 2 : 4; }

bool tex_bind(const Device& d, uint32_t off, uint32_t w, uint32_t h, uint8_t fmt, TexBind& t) {
    uint64_t vram;
    if (!w || !h || w > 8192 || h > 8192 || !to_vram(d, off, uint64_t{w} * h * tex_bpp(fmt), vram)) return false;
    t = {vram, w, h, fmt, w * tex_bpp(fmt), false, false, false, false, false, 1, {vram}, false};
    return true;
}

uint32_t mip(uint32_t v, uint32_t l) { return v >> l ? v >> l : 1; }

// The mip levels of hw_set_tex_meta for unit, when the draw samples with a mipmap min filter.
void tex_bind_mips(const Device& d, uint32_t unit, TexBind& t) {
    const Accel& a = *d.accel;
    const uint32_t bpp = tex_bpp(t.fmt);
    for (uint32_t l = 1; l < a.tex_levels[unit]; ++l) {
        uint64_t vram;
        if (!to_vram(d, a.tex_mip_off[unit][l - 1], uint64_t{mip(t.w, l)} * mip(t.h, l) * bpp, vram)) break;
        t.lvl[l] = vram, t.levels = l + 1;
    }
}

// Bytes from level 0 to the end of the last source level.
uint64_t tex_span(const TexBind& t) {
    const uint32_t l = t.levels - 1;
    return t.lvl[l] - t.vram + uint64_t{mip(t.w, l)} * mip(t.h, l) * tex_bpp(t.fmt);
}

bool tex_mip(Device& d, TexBind& t) {
    TexMip* m = mip_chain(d, t.lvl, t.levels, t.w, t.h, 1, tex_bpp(t.fmt), tex_span(t));
    if (!m) return false;
    t.vram = m->mem.vram, t.block = true;
    return true;
}

// Linear TICs need a 64-byte pitch and a 256-byte aligned base: other textures sample a padded copy, made
// by the 2D engine (R16_UNORM for 16-bit texels, so no conversion happens) and kept until the range changes.
bool tex_pad(Device& d, TexBind& t) {
    if (!(t.pitch & 63) && !(t.vram & 0xff)) return true;
    Accel& a = *d.accel;
    const uint32_t bpp = tex_bpp(t.fmt);
    TexPad* p = nullptr;
    for (TexPad& o : a.pads)
        if (o.key == t.vram && o.w == t.w && o.h == t.h && o.bpp == bpp) p = &o;
    if (!p) {
        TexPad n;
        n.key = t.vram, n.w = t.w, n.h = t.h, n.bpp = bpp, n.pitch = align_up(t.w * bpp, 64);
        while (!(n.mem = d.alloc(d.gpu_heap, uint64_t{n.pitch} * t.h, 0x100)))
            if (!evict_oldest(d)) return false;
        if (!a.pads.push(n)) {
            d.gpu_heap.release(n.mem.vram, n.mem.size);
            return false;
        }
        p = &a.pads[a.pads.size() - 1];
    }
    if (!p->valid) {
        const uint32_t fmt = bpp == 4 ? kFmtBgra8 : kFmtR16;
        for (uint32_t y = 0; y < t.h; ++y) { // row by row: the source pitch is below 64 bytes or unaligned
            const uint64_t src = t.vram + uint64_t{y} * t.pitch, sb = src & ~uint64_t{0xff};
            Pb pb(d, kCopyWords);
            if (!pb.ok()) return false;
            copy_row(pb, {kVmBase + p->mem.vram + uint64_t{y} * p->pitch, p->pitch, t.w, 1, false, fmt},
                     {kVmBase + sb, 262144, 65536, 1, false, fmt}, static_cast<uint32_t>(src - sb) / bpp, t.w);
        }
        p->valid = true;
    }
    p->last_use = next_seq(d);
    t.vram = p->mem.vram, t.pitch = p->pitch;
    return true;
}

// One TIC/TSC pair in a ring slot whose previous user has completed (g80_texture.xml.h layouts).
uint32_t tex_entry(Device& d, const TexBind& t) {
    Accel& a = *d.accel;
    const uint32_t idx = a.tex_next;
    a.tex_next = (a.tex_next + 1) % kTexAccel;
    wait_seq(d, a.tex_seq[idx]);
    a.tex_seq[idx] = next_seq(d);
    // A8B8G8R8 / B5G6R5 / A4B4G4R4 / A1B5G5R5 UNORM with the swizzle of memory order B, G, R, A
    constexpr uint32_t kTicFmt[] = {0x2a712488, 0x3a712495, 0x2a712492, 0x2a712494};
    const uint64_t va = (t.block ? kVmColorBase : kVmBase) + t.vram;
    const uint32_t last = t.levels - 1;
    // NORMALIZED_COORDS | BORDER_SOURCE_COLOR | LAYOUT_PITCH | TWO_D_NO_MIPMAP | 0x1000 (Mesa linear TIC);
    // block-linear: TWO_D, GOB height 1, LOD quality high, header v2 with the level range (G84+, Mesa nv50_tex.c)
    const uint32_t fmt = kTicFmt[t.fmt < 4 ? t.fmt : 0];
    uint32_t tic[8] = {fmt, lo(va), 0xc005d000u | hi(va), t.pitch, t.w, 0x00010000u | t.h, 0, 0};
    if (t.block) {
        tic[2] = 0xc0005000u | hi(va), tic[3] = 0x00300000u, tic[4] = 0x80000000u | t.w;
        tic[5] = last << 28 | 0x00010000u | t.h, tic[6] = 0x03000000u;
        tic[7] = d.chip->cls_3d > 0x5097 ? last << 4 : 0u;
    }
    auto wrap = [](bool clamp, bool mirror) { return clamp ? 2u : mirror ? 1u : 0u; };
    const uint32_t filt = t.linear ? 2 : 1;
    const uint32_t tsc[8] = {0x00026000u | wrap(t.clamp_u, t.mirror_u) | wrap(t.clamp_v, t.mirror_v) << 3 | 2u << 6,
                             filt | filt << 4 | (last ? 2u : 1u) << 6, 0x00f00000, 0, 0, 0, 0, 0}; // mip NEAREST / NONE
    for (uint32_t i = 0; i < 8; ++i) {
        d.vwr32(a.txc.vram + idx * 32ull + i * 4, tic[i]);
        d.vwr32(a.txc.vram + 0x10000 + idx * 32ull + i * 4, tsc[i]);
    }
    return idx;
}

void emit_blend_zsa(Device& d, Pb& pb, bool has_z, bool z_write) {
    const Accel& a = *d.accel;
    const uint32_t st = a.flags;
    pb.mthd(k3d, mLogicOp, 0);
    if (d.chip->cls_3d >= 0x8597) pb.mthd(k3d, mBlendIndependent, 0); // GT215+ (nv50_blend_state_create); G86 traps
    const bool blend = st & abi::k3dStateBlend;
    uint32_t src = 0x4302, dst = 0x4303;
    if (st & abi::k3dStateBlendAdd) src = dst = 0x4001;
    else if (st & abi::k3dStateBlendMul2x) src = 0x4306, dst = 0x4300;
    else if (st & abi::k3dStateBlendMul) src = 0x4306, dst = 0x4000;
    else if (st & abi::k3dStateBlendSrcCol) src = 0x4307, dst = 0x4301;
    else if (st & abi::k3dStateBlendDstA) src = 0x4304, dst = 0x4305;
    if (blend) {
        pb.mthd(k3d, mBlendEquationRgb, 0x8006, src, dst, 0x8006, src);
        pb.mthd(k3d, mBlendFuncDstAlpha, dst);
    }
    pb.mthd(k3d, mBlendEnableCommon, 1);
    pb.mthd(k3d, mBlendEnable, blend ? 1 : 0);
    pb.mthd(k3d, mColorMaskCommon, 1);
    pb.mthd(k3d, mColorMask, (st & abi::k3dStateNoColorWrite) ? 0 : 0x1111);

    const bool z_en = has_z && (st & abi::k3dStateDepthTest);
    const bool z_wr = has_z && (z_write || (st & abi::k3dStateDepthWrite));
    uint32_t zf = 0x201;
    if (st & abi::k3dStateDepthAlways) zf = 0x207;
    else if (st & abi::k3dStateDepthLeq) zf = 0x203;
    else if (st & abi::k3dStateDepthGeq) zf = 0x206;
    else if (st & abi::k3dStateDepthGt) zf = 0x204;
    else if (st & abi::k3dStateDepthEq) zf = 0x202;
    else if (st & abi::k3dStateDepthNeq) zf = 0x205;
    // GL writes depth only while the test is enabled; ALWAYS keeps z_write-only draws working.
    pb.mthd(k3d, mDepthTest, (z_en || z_wr) ? 1 : 0);
    pb.mthd(k3d, mDepthWrite, z_wr ? 1 : 0);
    pb.mthd(k3d, mDepthFunc, z_en ? zf : 0x207);
    pb.mthd(k3d, mDepthBounds, 0);

    const bool st_en = has_z && (st & abi::k3dStateStencilTest);
    if (st_en) {
        pb.mthd(k3d, mStencilEnable, 1, nv_stencil_op(a.st_sfail), nv_stencil_op(a.st_zfail),
                nv_stencil_op(a.st_zpass), nv_cmp(a.st_func));
        pb.mthd(k3d, mStencilFrontRef, a.st_ref, a.st_wmask, a.st_mask); // FUNC_REF, MASK, FUNC_MASK
    } else {
        pb.mthd(k3d, mStencilEnable, 0);
    }
    pb.mthd(k3d, mStencilTwoSide, 0);

    const bool at = st & abi::k3dStateAlphaTest;
    pb.mthd(k3d, mAlphaTest, at ? 1 : 0);
    if (at) pb.mthd(k3d, mAlphaRef, fu(static_cast<float>(a.alpha_ref) / 255.0f), nv_cmp(a.alpha_func));
}
constexpr uint32_t kBlendWords = 50;

struct Attr {
    uint32_t loc, fmt, offset;
};

struct Draw {
    uint32_t dst, pitch_px, z_off;
    bool z_write;
    TexBind tex[2];
    uint32_t ntex;
    FpKey fk;
    bool rhw, spec;
    const void* verts;
    uint32_t stride, tris;
    Attr attr[5];
    uint32_t nattr;
};

bool ff_progs(Device& d, const Draw& dr, Prog*& vp, Prog*& fp) {
    const uint32_t vkey = 0x80000000u | (dr.rhw ? 1u : 0u) | (dr.spec ? 2u : 0u) | dr.ntex << 2;
    vp = ff_prog(d, vkey, [&](S::Module& m) { return ff_build_vp(m, dr.rhw, dr.spec, dr.ntex); });
    fp = ff_prog(d, dr.fk.bits(), [&](S::Module& m) { return ff_build_fp(m, dr.fk); });
    return vp && fp;
}

bool draw_hw(Device& d, const Draw& dr) {
    Accel& a = *d.accel;
    if (!dr.tris || !rect_ok(dr.pitch_px, 0, 0, 1, 1) || !linear_target_ok(d, dr.dst, dr.pitch_px)) return false;
    const uint32_t pitch = dr.pitch_px * 4;
    uint64_t dst;
    if (!to_vram(d, dr.dst, pitch, dst)) return false;
    uint32_t W = dr.pitch_px, H = rows_avail(d, dst, pitch);
    const bool has_z = dr.z_off != 0xffffffffu;
    ZSurf* z = nullptr;
    uint64_t zkey = 0;
    if (has_z) {
        // A depth BO the GPU never cleared has no known size: such draws stay in software.
        if (!a.z24s8 || !to_vram(d, dr.z_off, 1, zkey) || !(z = zeta_find(a, zkey)) || z->fmt != kZetaFmtZ24S8) return false;
        if (W > z->pitch_px) W = z->pitch_px;
        if (H > z->height) H = z->height;
        if (!(z = zeta_acquire(d, zkey, z->pitch_px, z->height, false))) return false;
    }
    if (!W || !H) return false;
    TexBind tb[2]{};
    for (uint32_t t = 0; t < dr.ntex; ++t) {
        resolve(d, dr.tex[t].vram, tex_span(dr.tex[t]));
        tb[t] = dr.tex[t];
        if (tb[t].levels > 1 ? !tex_mip(d, tb[t]) : !tex_pad(d, tb[t])) return false;
    }
    // Zeta needs a block-linear colour target; without depth a current copy stays the target (order, no load).
    CSurf* cs = csurf_find(a, dst, pitch);
    if (cs && !cs->active && !cs->clean) cs = nullptr;
    if (!csurf_unwide(d, cs)) return false;
    if (has_z || cs) {
        if (cs && (cs->w != W || cs->h != H) && !has_z) W = cs->w, H = cs->h;
        if (!(cs = csurf_acquire(d, dst, pitch, W, H, false))) return false;
    }
    Prog *vp, *fp;
    if (!ff_progs(d, dr, vp, fp)) return false;

    const uint32_t per_seg = static_cast<uint32_t>(a.vtx.seg_bytes()) / (3 * dr.stride);
    const auto* src = static_cast<const uint8_t*>(dr.verts);
    for (uint32_t done = 0; done < dr.tris;) {
        const uint32_t tris = dr.tris - done < per_seg ? dr.tris - done : per_seg;
        const uint32_t bytes = tris * 3 * dr.stride;
        uint64_t vb;
        if (!a.vtx.alloc(d, bytes, 256, vb)) return false;
        volatile uint32_t* out = d.cpu32(vb);
        for (uint32_t i = 0; i < bytes; i += 4) {
            uint32_t v;
            __builtin_memcpy(&v, src + i, 4);
            if (dr.rhw && (i % dr.stride) == 12 && (v & 0x7fffffff) == 0) v = fu(1.0f);
            out[i / 4] = abi::cpu_to_le32(v);
        }
        uint32_t tix[2]{};
        for (uint32_t t = 0; t < dr.ntex; ++t) tix[t] = tex_entry(d, tb[t]);

        Pb pb(d, 200 + kRtWords + kZetaWords + kBlendWords + kLinkageWords + 2 * kProgramWords + kPipeLeaveWords);
        if (!pb.ok()) return false;
        take_3d(d, pb);
        if (a.code_dirty) {
            pb.mthd(k3d, mCodeCbFlush, 0);
            a.code_dirty = false;
        }
        if (cs) rt_block(pb, *cs);
        else rt_pitch(pb, dst, pitch, W, H);
        zeta_bind(pb, z);
        pb.mthd(k3d, mVpScale, fu(W * 0.5f), fu(H * 0.5f), fu(1.0f), fu(W * 0.5f), fu(H * 0.5f), fu(0.0f));
        if (a.flags & abi::k3dStateScissor) {
            const uint32_t x0 = a.sc_x < W ? a.sc_x : W, y0 = a.sc_y < H ? a.sc_y : H;
            const uint64_t x1_64 = uint64_t{a.sc_x} + a.sc_w, y1_64 = uint64_t{a.sc_y} + a.sc_h;
            const uint32_t x1 = x1_64 > W ? W : static_cast<uint32_t>(x1_64);
            const uint32_t y1 = y1_64 > H ? H : static_cast<uint32_t>(y1_64);
            pb.mthd(k3d, mScissorEnable, 1, x1 << 16 | x0, y1 << 16 | y0);
        } else {
            pb.mthd(k3d, mScissorEnable, 1, W << 16, H << 16);
        }

        // c[1] of the VP: NDC scale/offset; c[1] of the FP: fog colour
        auto ch = [&](uint32_t s) { return fu(static_cast<float>((a.fog_rgb >> s) & 0xff) / 255.0f); };
        pb.mthd(k3d, mCbAddr, cb_index(kStageVp, 1));
        pb.hdr(k3d, mCbData, 4, true);
        const uint32_t vc[4] = {fu(2.0f / W), fu(2.0f / H), fu(-1.0f), fu(-1.0f)};
        for (uint32_t v : vc) pb.word(v);
        pb.mthd(k3d, mCbAddr, cb_index(kStageFp, 1));
        pb.hdr(k3d, mCbData, 4, true);
        const uint32_t fc[4] = {ch(16), ch(8), ch(0), fu(1.0f)};
        for (uint32_t v : fc) pb.word(v);

        emit_blend_zsa(d, pb, has_z, dr.z_write);

        if (dr.ntex) {
            pb.mthd(k3d, mTicFlush, 0);
            pb.mthd(k3d, mTscFlush, 0);
            pb.mthd(k3d, mTexCacheCtl, 0x20);
            for (uint32_t t = 0; t < dr.ntex; ++t) {
                pb.mthd(k3d, mBindTsc + kStageFp * 8, tix[t] << 12 | t << 4 | 1);
                pb.mthd(k3d, mBindTic + kStageFp * 8, tix[t] << 9 | t << 1 | 1);
            }
        }
        emit_program(pb, *vp);
        emit_program(pb, *fp);
        emit_linkage(&pb, *vp, *fp);

        const uint64_t vva = kVmBase + vb, vend = vva + bytes - 1;
        uint32_t used = 0;
        for (uint32_t i = 0; i < dr.nattr; ++i) used |= 1u << dr.attr[i].loc;
        for (uint32_t i = 0; i < 16; ++i)
            if (a.fetch_mask & ~used & (1u << i)) pb.mthd(k3d, mVtxFetch + i * 16, 0);
        a.fetch_mask = used;
        for (uint32_t i = 0; i < dr.nattr; ++i) {
            const Attr& at = dr.attr[i];
            pb.mthd(k3d, mVtxAttrib + at.loc * 4, at.fmt | at.loc);
            pb.mthd(k3d, mVtxFetch + at.loc * 16, 0x20000000u | dr.stride, hi(vva + at.offset), lo(vva + at.offset), 0);
            pb.mthd(k3d, mVtxLimit + at.loc * 8, hi(vend), lo(vend));
        }
        pb.mthd(k3d, mVtxArrayFlush, 0);
        pb.mthd(k3d, mVertexBegin, 4); // TRIANGLES
        pb.mthd(k3d, mVbFirst, 0, tris * 3);
        pb.mthd(k3d, mVertexEnd, 0);

        vp->last_use = fp->last_use = next_seq(d);
        a.vtx.used(d, vb, bytes);
        for (uint32_t t = 0; t < dr.ntex; ++t) a.tex_seq[tix[t]] = next_seq(d);
        if (z) z->last_use = next_seq(d);
        if (cs) cs->last_use = next_seq(d);
        src += bytes;
        done += tris;
    }
    if (!cs) { // drawn straight into the pitch target: rows the triangles cover (y is the second float)
        float y0 = static_cast<float>(H), y1 = 0.0f;
        const auto* vs = static_cast<const uint8_t*>(dr.verts);
        for (uint32_t i = 0; i < dr.tris * 3; ++i) {
            float y;
            __builtin_memcpy(&y, vs + uint64_t{i} * dr.stride + 4, 4);
            if (y < y0) y0 = y;
            if (y > y1) y1 = y;
        }
        const uint32_t r0 = y0 > 0.0f ? static_cast<uint32_t>(y0) : 0;
        const uint32_t r1 = y1 + 1.0f < static_cast<float>(H) ? static_cast<uint32_t>(y1) + 1 : H;
        if (r1 > r0) pad_dirty(d, dst + uint64_t{r0} * pitch, uint64_t{r1 - r0} * pitch);
    }
    return true;
}

Draw gouraud_draw(const Accel& a) {
    Draw dr{};
    dr.dst = a.b_dst, dr.pitch_px = a.b_pitch, dr.z_off = a.b_z, dr.z_write = a.b_zw;
    dr.verts = a.batch.data(), dr.stride = sizeof(Accel::GVtx), dr.tris = static_cast<uint32_t>(a.batch.size() / 3);
    dr.attr[0] = {0, kAttrFloat3, 0};
    dr.attr[1] = {1, kAttrUnorm4Bgra, 12};
    dr.nattr = 2;
    dr.fk.fog = false; // WARP fog uses the specular alpha, which Gouraud vertices do not carry
    return dr;
}

// A refused draw is done in software on the pitch surfaces: driver copies are written back first.
bool draw(Device& d, const Draw& dr) {
    if (draw_hw(d, dr)) return true;
    resolve(d);
    return false;
}

TexBind tex_state(TexBind t, bool lin, bool cu, bool cv, bool mu, bool mv) {
    t.linear = lin, t.clamp_u = cu, t.clamp_v = cv, t.mirror_u = mu, t.mirror_v = mv;
    return t;
}

FpKey fp_key(const Accel& a, uint32_t ntex, uint32_t t1f) {
    const uint32_t st = a.flags;
    FpKey k;
    k.ntex = static_cast<uint8_t>(ntex);
    k.env0 = (st & abi::k3dStateTexAdd) ? TexEnv::kAdd : (st & abi::k3dStateTexMod2x) ? TexEnv::kModulate2x : TexEnv::kModulate;
    const bool decal1 = t1f & abi::kDualTex1Decal, add1 = !decal1 && (t1f & abi::kDualTex1Add);
    const bool mod2x1 = !decal1 && !add1 && (t1f & abi::kDualTex1Mod2x);
    k.env1 = decal1 ? TexEnv::kDecal : add1 ? TexEnv::kAdd : mod2x1 ? TexEnv::kModulate2x : TexEnv::kModulate;
    if (ntex < 2) k.env1 = TexEnv::kModulate;
    k.color_sum = st & abi::k3dStateColorSum;
    k.fog = a.fog;
    return k;
}

void warp_attrs(Draw& dr) {
    dr.attr[0] = {0, kAttrFloat4, 0};
    dr.attr[1] = {1, kAttrUnorm4Bgra, 16};
    dr.attr[2] = {2, kAttrUnorm4Bgra, 20};
    dr.attr[3] = {3, kAttrFloat2, 24};
    dr.attr[4] = {4, kAttrFloat2, 32};
    dr.nattr = 3 + dr.ntex;
    if (!dr.spec) dr.attr[2] = dr.attr[3], dr.attr[3] = dr.attr[4], --dr.nattr;
}

bool hw_draw_tex_tris_f(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t z_off, bool z_write, uint32_t tex,
                        uint32_t tw, uint32_t th, const abi::GpuWarpVtx1F* v, uint32_t tris) {
    Device& d = dev(self);
    batch_flush(d);
    const Accel& a = *d.accel;
    Draw dr{};
    dr.dst = dst, dr.pitch_px = pitch_px, dr.z_off = z_off, dr.z_write = z_write;
    dr.ntex = 1, dr.verts = v, dr.stride = sizeof(abi::GpuWarpVtx1F), dr.tris = tris, dr.rhw = true;
    TexBind t;
    if (!tex_bind(d, tex, tw, th, a.tex_fmt[0], t)) return resolve(d), false;
    const uint32_t st = a.flags;
    if (st & abi::k3dStateTexMipmap) tex_bind_mips(d, 0, t);
    dr.tex[0] = tex_state(t, st & abi::k3dStateTexFilterLin, st & abi::k3dStateTexClampU, st & abi::k3dStateTexClampV,
                          st & abi::k3dStateTexMirrorU, st & abi::k3dStateTexMirrorV);
    dr.fk = fp_key(a, 1, 0);
    dr.spec = dr.fk.color_sum || dr.fk.fog;
    warp_attrs(dr);
    return draw(d, dr);
}

bool hw_draw_dual_tex_tris_f(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t z_off, bool z_write,
                             uint32_t tex0, uint32_t t0w, uint32_t t0h, uint32_t tex1, uint32_t t1w, uint32_t t1h,
                             uint32_t t1f, const abi::GpuWarpVtx2F* v, uint32_t tris) {
    Device& d = dev(self);
    batch_flush(d);
    const Accel& a = *d.accel;
    Draw dr{};
    dr.dst = dst, dr.pitch_px = pitch_px, dr.z_off = z_off, dr.z_write = z_write;
    dr.ntex = 2, dr.verts = v, dr.stride = sizeof(abi::GpuWarpVtx2F), dr.tris = tris, dr.rhw = true;
    TexBind t0, t1;
    if (!tex_bind(d, tex0, t0w, t0h, a.tex_fmt[0], t0) || !tex_bind(d, tex1, t1w, t1h, a.tex_fmt[1], t1))
        return resolve(d), false;
    const uint32_t st = a.flags;
    if (st & abi::k3dStateTexMipmap) tex_bind_mips(d, 0, t0);
    if (t1f & abi::kDualTex1Mipmap) tex_bind_mips(d, 1, t1);
    dr.tex[0] = tex_state(t0, st & abi::k3dStateTexFilterLin, st & abi::k3dStateTexClampU, st & abi::k3dStateTexClampV,
                          st & abi::k3dStateTexMirrorU, st & abi::k3dStateTexMirrorV);
    dr.tex[1] = tex_state(t1, t1f & abi::kDualTex1FilterLin, t1f & abi::kDualTex1ClampU, t1f & abi::kDualTex1ClampV,
                          false, false);
    dr.fk = fp_key(a, 2, t1f);
    dr.spec = dr.fk.color_sum || dr.fk.fog;
    warp_attrs(dr);
    return draw(d, dr);
}

// Gouraud triangles are collected per target/depth/state and drawn as one vertex array.
bool gouraud_tri(Device& d, uint32_t dst, uint32_t pitch_px, uint32_t z_off, bool z_write, int32_t x0, int32_t y0,
                 int32_t z0, uint32_t c0, int32_t x1, int32_t y1, int32_t z1, uint32_t c1, int32_t x2, int32_t y2,
                 int32_t z2, uint32_t c2) {
    Accel& a = *d.accel;
    if (!rect_ok(pitch_px, 0, 0, 1, 1) || !linear_target_ok(d, dst, pitch_px)) return false;
    if (a.batch.size() && (a.b_dst != dst || a.b_pitch != pitch_px || a.b_z != z_off || a.b_zw != z_write))
        batch_flush(d);
    uint64_t key;
    const ZSurf* zsurf = z_off != 0xffffffffu && a.z24s8 && to_vram(d, z_off, 1, key) ? zeta_find(a, key) : nullptr;
    if (z_off != 0xffffffffu && (!zsurf || zsurf->fmt != kZetaFmtZ24S8)) return false;
    a.b_dst = dst, a.b_pitch = pitch_px, a.b_z = z_off, a.b_zw = z_write;
    Prog *vp, *fp;
    if (!a.batch.size() && !ff_progs(d, gouraud_draw(a), vp, fp)) return false; // batch only what can be drawn
    // Software semantics: one alpha per triangle, the mean of the vertex alphas with 0 read as 255.
    auto al = [](uint32_t c) { return (c >> 24) ? c >> 24 : 255u; };
    const uint32_t alpha = (al(c0) + al(c1) + al(c2)) / 3u;
    auto zf = [](int32_t z) { return static_cast<float>(z < 0 ? 0 : z > 65535 ? 65535 : z) / 65535.0f; };
    auto vtx = [&](int32_t x, int32_t y, int32_t z, uint32_t c) {
        return Accel::GVtx{static_cast<float>(x), static_cast<float>(y), zf(z), (c & 0x00ffffffu) | alpha << 24};
    };
    return (a.batch.push(vtx(x0, y0, z0, c0)) && a.batch.push(vtx(x1, y1, z1, c1)) && a.batch.push(vtx(x2, y2, z2, c2))) ||
           (a.batch.resize(a.batch.size() / 3 * 3), false);
}

// Refused triangles are drawn in software after the batch and the driver copies are written back.
bool hw_draw_gouraud_tri(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t z_off, bool z_write, int32_t x0,
                         int32_t y0, int32_t z0, uint32_t c0, int32_t x1, int32_t y1, int32_t z1, uint32_t c1,
                         int32_t x2, int32_t y2, int32_t z2, uint32_t c2) {
    Device& d = dev(self);
    if (gouraud_tri(d, dst, pitch_px, z_off, z_write, x0, y0, z0, c0, x1, y1, z1, c1, x2, y2, z2, c2)) return true;
    batch_flush(d);
    resolve(d);
    return false;
}

bool hw_upload_tex(FbDev* self, uint32_t tex, uint32_t tex_w, uint32_t tex_h, uint32_t x, uint32_t y, uint32_t w,
                   uint32_t h, const uint32_t* px) {
    Device& d = dev(self);
    uint64_t vram;
    if (!w || !h || tex_w > kMaxDim || tex_h > kMaxDim || uint64_t{x} + w > tex_w || uint64_t{y} + h > tex_h ||
        !to_vram(d, tex, uint64_t{tex_w} * tex_h * 4, vram))
        return false;
    batch_flush(d);
    csurf_dirty(d, vram, uint64_t{tex_w} * tex_h * 4);
    return sifc_rect(d, vram, tex_w, tex_h, x, y, w, h, px);
}

bool hw_upload_tex16(FbDev* self, uint32_t tex, uint32_t tex_w, uint32_t tex_h, uint32_t x, uint32_t y, uint32_t w,
                     uint32_t h, const uint16_t* px) {
    Device& d = dev(self);
    uint64_t vram;
    if (!w || !h || tex_w > kMaxDim || tex_h > kMaxDim || uint64_t{x} + w > tex_w || uint64_t{y} + h > tex_h ||
        !to_vram(d, tex, uint64_t{tex_w} * tex_h * 2, vram))
        return false;
    batch_flush(d);
    csurf_dirty(d, vram, uint64_t{tex_w} * tex_h * 2);
    return sifc_rect16(d, vram, tex_w, tex_h, x, y, w, h, px);
}

// End of a gpu-srv command buffer: at most kFlushesInFlight of them queue on the GPU, so the queue stays short
// against the fence timeout and the CPU does not run frames ahead.
void hw_flush(FbDev* self) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    batch_flush(d);
    // Back buffers resolve when they are flipped to; only the displayed surface must be current now.
    resolve_colour(d, d.disp && d.disp->surf ? d.disp->surf : d.scanout_vram, d.base.fb_bytes);
    const uint32_t seq = fence_emit(d);
    push_kick(d);
    wait_seq(d, a.flush_seq[a.flush_next]);
    a.flush_seq[a.flush_next] = seq;
    a.flush_next = (a.flush_next + 1) % kFlushesInFlight;
}

void hw_wait_idle(FbDev* self) {
    Device& d = dev(self);
    batch_flush(d);
    resolve(d);
    csurf_dirty(d); // the CPU may write any surface next
    (void)gr_drain(d);
}

// A CPU read needs only the read rectangle of a colour copy written back; the copy keeps rendering.
bool hw_sync_read(FbDev* self, uint64_t vram_off, uint32_t x, uint32_t y, uint32_t w, uint32_t h) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    batch_flush(d);
    uint64_t key;
    if (!to_vram(d, vram_off, 1, key)) return false;
    for (size_t i = 0; i < a.cs.size(); ++i) {
        CSurf& c = a.cs[i];
        if (!c.active) continue;
        // layered copies are keyed at layer 0: a later layer goes back whole
        if (c.layers > 1 && key > c.key && key < c.key + csurf_span(c)) {
            if (!resolve_one(d, c)) return false;
            continue;
        }
        if (c.key != key) continue;
        if (x >= c.w || y >= c.h) break;
        const uint32_t rw = w < c.w - x ? w : c.w - x, rh = h < c.h - y ? h : c.h - y;
        if ((rw == c.w && rh == c.h) || !pitch_aligned(c) || c.b128) { // unaligned pitch surfaces copy row by row
            if (!resolve_one(d, c)) return false;
            break;
        }
        Pb pb(d, kCopyWords);
        if (!pb.ok()) return false;
        copy_rect(pb, pitch_of(c), block_of(c), x, y, x, y, rw, rh);
        pad_dirty(d, key + uint64_t{y} * c.pitch, uint64_t{rh} * c.pitch);
        c.last_use = next_seq(d); // still active: the rest of the copy stays newer than the pitch surface
        break;
    }
    for (size_t i = 0; i < a.zs.size(); ++i)
        if (a.zs[i].active && key >= a.zs[i].key && key < a.zs[i].key + zeta_span(a.zs[i]) && !zeta_resolve_one(d, a.zs[i]))
            return false;
    // Also covers engines still writing the pitch surface directly: the fence passes before PGRAPH finishes
    return gr_drain(d);
}

} // namespace

bool stage_map(Device& d) {
    Staging& st = d.stage;
    if (!st.bytes || st.mapped) return st.bytes != 0;
    if (!(st.mapped = vm_map_sys(d, 0, st.phys, st.bytes) &&
                      vm_map_sys(d, st.bytes, st.report_phys, Staging::kReportBytes))) {
        d.log("stage: system memory window not mapped, staging off at phys ", st.phys);
        return (st.bytes = 0), false;
    }
    *st.report = 0;
    st.report_seq = 0;
    st.slots.clear();
    for (uint32_t o = 0; o + Staging::kSlotBytes <= st.bytes; o += Staging::kSlotBytes)
        if (!st.slots.push({st.cpu + o, o, 0})) return (st.bytes = 0), (st.mapped = false);
    st.next_slot = 0, st.sys_end = st.bytes + Staging::kReportBytes;
    d.log("stage: DMA staging bytes ", st.bytes, " at phys ", st.phys);
    return true;
}

namespace {

volatile uint32_t* stage_report(Device& d) { return d.stage.report; }

// 3D QUERY_GET of the next sequence into the report page (Mesa nv50_screen_fence_emit), unlike a fence, which
// passes once PFIFO handed the methods on; `drain` serializes 2D and 3D first for data the CPU reads next.
uint32_t stage_fence(Device& d, bool drain = false) {
    Staging& st = d.stage;
    Pb pb(d, 9);
    if (!pb.ok()) return 0;
    const uint64_t va = kVmSysBase + st.bytes; // the report page
    if (!++st.report_seq) st.report_seq = 1;
    if (drain) pb.mthd(k2d, mSerialize, 0), pb.mthd(k3d, mSerialize, 0);
    pb.mthd(k3d, mQueryAddress, hi(va), lo(va), st.report_seq, 0x1000f010u); // SHORT | UNIT_CROP | UNK4
    return st.report_seq;
}

bool report_done(Device& d, uint32_t seq) { return static_cast<int32_t>(abi::le32_to_cpu(*stage_report(d)) - seq) >= 0; }

bool report_wait(Device& d, uint32_t seq) {
    auto done = [&] { return report_done(d, seq); };
    if (done()) return true;
    ++d.stage.stats.waits;
    push_kick(d);
    if (d.mmio.wait(2000 * kMsec, done)) return true;
    // A fence timeout reports a lost channel; PGRAPH idle without the report is a driver error
    ++d.stage.stats.idle_waits;
    d.log("stage: no report after 2 s, waiting for ", seq, " report holds ", abi::le32_to_cpu(*stage_report(d)));
    return gr_drain(d) && done();
}

bool slot_wait(Device& d, uint32_t& seq) {
    if (seq && !report_wait(d, seq)) return false;
    seq = 0;
    return true;
}

} // namespace

namespace {

// Another DMA allocation of free slots, used next in the ring
bool stage_grow(Device& d) {
    Staging& st = d.stage;
    uint64_t pa;
    uintptr_t va;
    if (st.grow_off || !st.chunks.reserve(st.chunks.size() + 1) || !d.sys.dma_alloc_any(Staging::kChunkBytes, pa, va))
        return !(st.grow_off = true);
    if (!vm_map_sys(d, st.sys_end, pa, Staging::kChunkBytes)) {
        (void)d.sys.dma_free(va, Staging::kChunkBytes);
        return !(st.grow_off = true);
    }
    const size_t n = Staging::kChunkBytes / Staging::kSlotBytes, at = st.slots.size();
    if (!st.slots.resize(st.slots.size() + n)) {
        vm_unmap_sys(d, st.sys_end, Staging::kChunkBytes);
        (void)d.sys.dma_free(va, Staging::kChunkBytes);
        return !(st.grow_off = true);
    }
    for (size_t i = 0; i < n; ++i)
        st.slots[at + i] = {reinterpret_cast<volatile uint8_t*>(va) + i * Staging::kSlotBytes,
                            static_cast<uint32_t>(st.sys_end + i * Staging::kSlotBytes), 0, 0};
    (void)st.chunks.push(va);
    st.sys_end += Staging::kChunkBytes;
    ++st.stats.grown;
    return true;
}

} // namespace

// Gives the grown allocations back once every staged copy passed and the GPU did not lag for kShrinkNs
void stage_shrink(Device& d) {
    Staging& st = d.stage;
    if (!st.chunks.size() || !report_done(d, st.report_seq) || d.mmio.ns() - st.lag_ns < Staging::kShrinkNs) return;
    const uint32_t base = st.bytes + Staging::kReportBytes;
    vm_unmap_sys(d, base, st.sys_end - base);
    for (uintptr_t va : st.chunks) (void)d.sys.dma_free(va, Staging::kChunkBytes);
    st.chunks.clear();
    size_t kept = 0;
    for (size_t i = 0; i < st.slots.size(); ++i)
        if (st.slots[i].off < base) st.slots[kept++] = st.slots[i];
    (void)st.slots.resize(kept);
    st.next_slot = 0, st.sys_end = base, st.burst = 0, st.grow_off = false;
    ++st.stats.shrunk;
}

bool stage_slot(Device& d, uint32_t& off, uint8_t*& cpu) {
    Staging& st = d.stage;
    // The burst restarts once the GPU caught up with every staged copy; a slot still in use while the burst exceeds
    // the staging means the GPU lags, more slots let the CPU go on
    if (report_done(d, st.report_seq)) {
        st.burst = 0;
        stage_shrink(d);
    } else if (st.chunks.size()) {
        st.lag_ns = d.mmio.ns();
    }
    // the free slot used last, else the one used longest ago, which the GPU finishes first
    size_t pick = st.slots.size(), oldest = 0;
    for (size_t i = 0; i < st.slots.size(); ++i) {
        const Staging::Slot& o = st.slots[i];
        if ((!o.seq || report_done(d, o.seq)) && (pick == st.slots.size() || o.used > st.slots[pick].used)) pick = i;
        if (o.used < st.slots[oldest].used) oldest = i;
    }
    if (pick == st.slots.size()) {
        const size_t had = st.slots.size();
        pick = st.burst >= had * uint64_t{Staging::kSlotBytes} && stage_grow(d) ? had : oldest;
        if (pick == had) st.lag_ns = d.mmio.ns();
    }
    st.next_slot = static_cast<uint32_t>(pick);
    Staging::Slot* s = &st.slots[pick];
    s->used = ++st.uses;
    off = s->off, cpu = const_cast<uint8_t*>(s->cpu);
    return slot_wait(d, s->seq);
}

bool stage_used(Device& d, uint32_t bytes) {
    Staging& st = d.stage;
    if (!(st.slots[st.next_slot].seq = stage_fence(d))) return false;
    push_kick(d);
    st.burst += bytes;
    return true;
}

bool stage_drain(Device& d) {
    for (Staging::Slot& s : d.stage.slots)
        if (!slot_wait(d, s.seq)) return false;
    return true;
}

bool stage_read_tiled(Device& d, uint64_t blk, uint32_t width_bytes, uint32_t height, uint32_t tile, uint32_t x_bytes,
                      uint32_t y, uint32_t line_bytes, uint32_t lines, uint32_t fmt2d, uint32_t texel, uint8_t* out) {
    Staging& st = d.stage;
    const uint32_t sp = (line_bytes + 63) & ~63u;
    const bool m2mf = width_bytes <= 65536; // M2MF breaks at the 64 KiB boundary of tiled rows (Mesa nv50_transfer.c)
    if (!st.bytes || !lines || sp > st.bytes || (!m2mf && (!texel || line_bytes % texel || x_bytes % texel))) return false;
    if (!stage_map(d) || !stage_drain(d)) return false;
    batch_flush(d);
    const uint32_t rows = st.bytes / sp;
    for (uint32_t r = 0; r < lines; r += rows) {
        const uint32_t n = lines - r < rows ? lines - r : rows;
        if (m2mf) {
            Pb pb(d, 2 + m2mf_tiled_words(n));
            if (!pb.ok()) return false;
            pb.mthd(k3d, mSerialize, 0);
            m2mf_tiled(pb, blk, width_bytes, height, x_bytes, y + r, kVmSysBase, sp, line_bytes, n, true, tile);
        } else {
            Pb pb(d, kCopyWords);
            if (!pb.ok()) return false;
            const Surf2d src{blk, 0, width_bytes / texel, height, true, fmt2d, tile};
            copy_rect(pb, {kVmSysBase, sp, line_bytes / texel, n, false, fmt2d}, src, 0, 0, x_bytes / texel, y + r,
                      line_bytes / texel, n);
        }
        // The fence after the report passes with it and retires the copy's sequence for later waits
        const uint32_t seq = stage_fence(d, true);
        if (!seq || !report_wait(d, seq) || !fence_wait(d, fence_emit(d))) return false;
        for (uint32_t i = 0; i < n; ++i)
            __builtin_memcpy(out + size_t{r + i} * line_bytes, const_cast<const uint8_t*>(st.cpu) + size_t{i} * sp, line_bytes);
    }
    return true;
}

namespace {

// Readback through the system memory staging: the 2D engine copies the rectangle from the colour copy or the
// pitch surface in chunks of rows, the CPU reads cached memory instead of single uncached BAR1 words.
bool hw_read_rect(FbDev* self, uint64_t vram_off, uint32_t level_off, uint32_t pitch, uint32_t x, uint32_t y, uint32_t w,
                  uint32_t h, uint32_t* dst) {
    if (level_off) return false; // colour and depth copies are tracked by surface
    Device& d = dev(self);
    Accel& a = *d.accel;
    Staging& st = d.stage;
    const uint32_t sp = (w * 4 + 63) & ~63u; // 2D pitches stay multiples of 64 bytes
    uint64_t key;
    // Small reads cost fewer BAR reads than a GPU copy round trip
    if (!st.bytes || uint64_t{w} * h < 256 || w > 8192 || sp > st.bytes || !to_vram(d, vram_off, uint64_t{pitch} * (y + h), key))
        return false;
    if (!stage_map(d) || !stage_drain(d)) return false;
    batch_flush(d);
    Surf2d src{kVmBase + key, pitch, pitch / 4, y + h, false};
    for (size_t i = 0; i < a.cs.size(); ++i)
        if (a.cs[i].active && a.cs[i].layers > 1 && key > a.cs[i].key && key < a.cs[i].key + csurf_span(a.cs[i])) {
            if (!resolve_one(d, a.cs[i])) return false; // a later layer of a layered copy
        } else if (a.cs[i].active && a.cs[i].key == key) {
            if (a.cs[i].pitch != pitch || a.cs[i].b128 || x + w > a.cs[i].w || y + h > a.cs[i].h) return false;
            src = block_of(a.cs[i]);
        }
    for (size_t i = 0; i < a.zs.size(); ++i)
        if (a.zs[i].active && key >= a.zs[i].key && key < a.zs[i].key + zeta_span(a.zs[i]) && !zeta_resolve_one(d, a.zs[i]))
            return false;
    if (!src.block && ((src.pitch & 63) || (key & 0xff) || x + w > pitch / 4)) return false;
    const uint32_t rows = st.bytes / sp;
    for (uint32_t r = 0; r < h; r += rows) {
        const uint32_t n = h - r < rows ? h - r : rows;
        {
            Pb pb(d, kCopyWords);
            if (!pb.ok()) return false;
            copy_rect(pb, {kVmSysBase, sp, w, n, false}, src, 0, 0, x, y + r, w, n);
        }
        // The fence after the report passes with it and retires the copy's sequence for later waits
        const uint32_t seq = stage_fence(d, true);
        if (!seq || !report_wait(d, seq) || !fence_wait(d, fence_emit(d))) return false;
        for (uint32_t i = 0; i < n; ++i) {
            const auto* row = reinterpret_cast<const uint32_t*>(const_cast<const uint8_t*>(st.cpu) + size_t{i} * sp);
            uint32_t* out = dst + size_t{r + i} * w;
            for (uint32_t j = 0; j < w; ++j) out[j] = row[j];
        }
    }
    return true;
}

// One-time object binding and 3D defaults (Mesa nv50_screen_init_hwctx order).
bool init_classes(Device& d) {
    Accel& a = *d.accel;
    const uint64_t vp = a.code[0].va(), fp = a.code[1].va(), tls = a.tls.va(), stack = a.stack.va();
    const uint64_t tic = a.txc.va(), tsc = tic + 0x10000;
    {
        Pb pb(d, 64);
        if (!pb.ok()) return false;
        pb.mthd(kM2mf, mObject, kHandleM2mf);
        pb.mthd(kM2mf, kM2mfDmaNotify, kHandleNotify, kHandleVm, kHandleVm); // NOTIFY, BUFFER_IN, BUFFER_OUT
        pb.mthd(k3d, mObject, kHandle3d);
        pb.mthd(k3d, mCondMode, 1);
        pb.mthd(k3d, mDmaNotify, kHandleVm);
        pb.hdr(k3d, mDmaZeta, 11);
        for (uint32_t i = 0; i < 11; ++i) pb.word(kHandleVm);
        pb.hdr(k3d, mDmaColor, 8);
        for (uint32_t i = 0; i < 8; ++i) pb.word(kHandleVm);
    }
    {
        Pb pb(d, 400);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mRegMode, 2); // STRIPED
        pb.mthd(k3d, mLanes, 0xf);
        pb.mthd(k3d, mWatchdog, 0x18);
        pb.mthd(k3d, mZetaComp, 0);
        pb.mthd(k3d, mRtComp, 0, 0, 0, 0, 0, 0, 0, 0);
        pb.mthd(k3d, mRtControl, 1);
        pb.mthd(k3d, mCsaa, 0);
        pb.mthd(k3d, mMsEnable, 0);
        pb.mthd(k3d, mMsMode, 0);
        pb.mthd(k3d, mMsCtrl, 0);
        pb.mthd(k3d, mPrimRestartDa, 1);
        pb.mthd(k3d, mBlendSeparateAlpha, 1);
        if (d.chip->cls_3d >= 0x8397) pb.mthd(k3d, 0x1664, 0); // NVA0_3D_TEX_MISC
        pb.mthd(k3d, mScreenYControl, 0);
        pb.mthd(k3d, mWindowOffset, 0, 0);
        pb.mthd(k3d, mZcullRegion, 0x3f);
        pb.mthd(k3d, mVpAddress, hi(vp), lo(vp));
        pb.mthd(k3d, mFpAddress, hi(fp), lo(fp));
        pb.mthd(k3d, mGpAddress, hi(vp), lo(vp));
        pb.mthd(k3d, mLocalAddress, hi(tls), lo(tls), static_cast<uint32_t>(__builtin_ctz(a.tls_thread / 8)));
        pb.mthd(k3d, mStackAddress, hi(stack), lo(stack), 4);
        // Constant buffers b = stage * 16 + slot over the constant segment; slots 0 and 1 bound for VP and FP.
        for (uint32_t s = 0; s < kCbStages; ++s)
            for (uint32_t i = 0; i < kCbSlots; ++i) {
                const uint64_t va = a.cb.va() + cb_offset(s, i);
                pb.mthd(k3d, mCbDefAddress, hi(va), lo(va), cb_index(s, i) << 16 | (cb_bytes(i) & 0xffff));
            }
        pb.hdr(k3d, mSetProgramCb, 4, true);
        pb.word(cb_index(kStageVp, 0) << 12 | 0 << 8 | kProgVp | 1);
        pb.word(cb_index(kStageVp, 1) << 12 | 1 << 8 | kProgVp | 1);
        pb.word(cb_index(kStageFp, 0) << 12 | 0 << 8 | kProgFp | 1);
        pb.word(cb_index(kStageFp, 1) << 12 | 1 << 8 | kProgFp | 1);
    }
    {
        Pb pb(d, 400);
        if (!pb.ok()) return false;
        // Out-of-bounds vertex fetches read zeros from the last 16 bytes of the constant segment.
        const uint64_t runout = a.cb.va() + a.cb.size - 16;
        pb.mthd(k3d, mRunout, hi(runout), lo(runout));
        for (uint32_t s = 0; s < 3; ++s) pb.mthd(k3d, mTexLimits + s * 4, 0x64); // 16 samplers, 64 TICs (fetch bindings 32..47)
        pb.mthd(k3d, mTicAddress, hi(tic), lo(tic), kTexEntries - 1);
        pb.mthd(k3d, mTscAddress, hi(tsc), lo(tsc), kTexEntries - 1);
        pb.mthd(k3d, mLinkedTsc, 0);
        pb.mthd(k3d, mClipRectsEn, 0);
        pb.mthd(k3d, mClipRectsMode, 0);
        pb.hdr(k3d, mClipRect, 16);
        for (uint32_t i = 0; i < 16; ++i) pb.word(0);
        pb.mthd(k3d, mClipIdEnable, 0);
        pb.mthd(k3d, mViewportTransform, 1);
        for (uint32_t i = 0; i < 16; ++i) {
            pb.mthd(k3d, mDepthRange + i * 16, fu(0.0f), fu(1.0f));
            pb.mthd(k3d, mVpHoriz + i * 16, 8192u << 16, 8192u << 16);
        }
        pb.mthd(k3d, mViewVolumeClip, 0x1080);
        pb.mthd(k3d, mClearFlags, 0x10); // CLEAR_RECT_VIEWPORT
        for (uint32_t i = 0; i < 16; ++i) pb.mthd(k3d, mScissorEnable + i * 16, 1, 8192u << 16, 8192u << 16);
        pb.mthd(k3d, mRasterizeEnable, 1);
        pb.mthd(k3d, mPointRasterRules, 0);
        pb.mthd(k3d, mFragColorClamp, 0x11111111);
        pb.mthd(k3d, mEdgeFlag, 1);
        pb.mthd(k3d, mVbElementBase, 0);
        if (d.chip->cls_3d >= 0x8297) pb.mthd(k3d, mVertexIdBase, 0);
        pb.mthd(k3d, mUnk0fdc, 1);
        pb.mthd(k3d, mUnk19c0, 1);
    }
    {
        Pb pb(d, 160);
        if (!pb.ok()) return false;
        emit_fixed_defaults(pb);
        pb.mthd(k3d, mSerialize, 0);
    }
    return fence_wait(d, fence_emit(d));
}

// Readback self-test: 3D clears of a pitch colour target and of a Z24S8 zeta, compared with the CPU.
// Any mismatch keeps the device on 2D.
void gpu_idle(Device& d) {
    (void)gr_drain(d);
    gr_poll_errors(d);
    fifo_poll_errors(d);
}

// Z24_S8 storage types keep stencil and depth bytes apart inside a GOB (measured on G86): the check counts bytes.
bool zs_is(Device& d, uint64_t vram, uint32_t px, uint8_t stencil, uint32_t& found) {
    uint32_t sb = 0, old = 0;
    for (uint32_t i = 0; i < px; ++i) {
        const uint32_t v = d.vrd32(vram + i * 4);
        for (uint32_t k = 0; k < 32; k += 8) sb += ((v >> k) & 0xff) == stencil, old += ((v >> k) & 0xff) == 0x5a;
    }
    found = sb << 16 | old;
    return sb == px && !old;
}
bool rgb_is(uint32_t px, uint32_t rgb) {
    for (uint32_t c = 0; c < 24; c += 8)
        if (((px >> c) & 0xff) - ((rgb >> c) & 0xff) + 1 > 2) return false;
    return true;
}

// Clears through a pitch target, a depth-only zeta clear, then the block-linear colour copy round trip with zeta.
bool self_test(Device& d) {
    constexpr uint32_t kW = 64, kH = 16;
    const Mem m = d.alloc(d.cpu_heap, kW * kH * 8, 0x10000);
    if (!m) return d.fail("accel3d: no vram for the self-test");
    d.vfill(m, 0x5a5a5a5a);
    const uint64_t color = m.vram, depth = m.vram + kW * kH * 4, last = color + (kH - 1) * kW * 4 + (kW - 1) * 4;
    ZSurf z;
    z.vram = depth, z.pitch_px = z.width_al = kW, z.height = z.height_al = kH;
    uint32_t px[3]{}, zs[2]{};
    bool ok = false;
    {
        Pb pb(d, 40 + kZclearWords);
        if (pb.ok()) {
            rt_pitch(pb, color, kW * 4, kW, kH);
            pb.mthd(k3d, mZetaEnable, 0);
            pb.mthd(k3d, mClearColor, fu(1.0f), fu(0.5f), fu(0.0f), fu(1.0f));
            pb.mthd(k3d, mColorMask, 0x1111);
            pb.mthd(k3d, mClearBuffers, 0x3c);
            emit_zclear(pb, &z, kW, kH, 0.5f, 0x3c, 3); // depth bytes 0x80/0x00 or 0x7f/0xff
            ok = true;
        }
    }
    gpu_idle(d);
    px[0] = d.vrd32(last);
    ok = zs_is(d, depth, kW * kH, 0x3c, zs[0]) && ok && rgb_is(px[0], 0xff8000);
    CSurf* c = ok ? csurf_acquire(d, color, kW * 4, kW, kH, false) : nullptr;
    if (c) {
        gpu_idle(d);
        for (uint32_t i = 0; i < kW * kH; ++i) d.vwr32(color + i * 4, 0x5a5a5a5a);
        resolve(d, color, 4);
        gpu_idle(d);
        px[1] = d.vrd32(last);
        c = rgb_is(px[1], 0xff8000) ? csurf_acquire(d, color, kW * 4, kW, kH, true) : nullptr;
    }
    if (c) {
        {
            Pb pb(d, 40 + kZetaWords);
            if (pb.ok()) {
                rt_block(pb, *c);
                zeta_bind(pb, &z);
                pb.mthd(k3d, mClearColor, fu(0.0f), fu(0.0f), fu(1.0f), fu(1.0f));
                pb.mthd(k3d, mClearDepth, fu(0.25f));
                pb.mthd(k3d, mClearStencil, 0x11);
                pb.mthd(k3d, mClearBuffers, 0x3f);
            }
        }
        resolve(d);
        gpu_idle(d);
        px[2] = d.vrd32(last);
        ok = zs_is(d, depth, kW * kH, 0x11, zs[1]) && rgb_is(px[2], 0x0000ff);
    } else {
        ok = false;
    }
    Accel& a = *d.accel;
    for (size_t i = 0; i < a.cs.size(); ++i) csurf_release(d, a.cs[i]);
    a.cs.clear();
    d.log("accel3d: self-test pitch clear ", px[0], " stencil/stale bytes ", zs[0]);
    d.log("accel3d: self-test block copy ", px[1]);
    d.log("accel3d: self-test block clear ", px[2], " stencil/stale bytes ", zs[1]);
    d.cpu_heap.release(m.vram, m.size);
    return ok || d.fail("accel3d: self-test readback mismatch");
}

} // namespace

void m2mf_tiled(Pb& pb, uint64_t blk, uint32_t width_bytes, uint32_t height, uint32_t x_bytes, uint32_t y, uint64_t lin,
                uint32_t pitch, uint32_t line_bytes, uint32_t lines, bool to_linear, uint32_t tile) {
    const uint32_t tiled = to_linear ? 0x0200 : 0x021c, linear = to_linear ? 0x021c : 0x0200; // LINEAR_IN / OUT
    pb.mthd(kM2mf, tiled, 0, tile, width_bytes, height, 1, 0); // one slice at z 0
    pb.mthd(kM2mf, linear, 1);
    pb.mthd(kM2mf, to_linear ? 0x0318 : 0x0314, pitch); // PITCH_OUT / PITCH_IN
    for (uint32_t done = 0; done < lines;) {
        const uint32_t n = lines - done < kM2mfTiledLines ? lines - done : kM2mfTiledLines;
        const uint64_t l = lin + uint64_t{done} * pitch, si = to_linear ? blk : l, di = to_linear ? l : blk;
        pb.mthd(kM2mf, 0x0238, hi(si), hi(di)); // OFFSET_IN_HIGH, OFFSET_OUT_HIGH
        pb.mthd(kM2mf, 0x030c, lo(si), lo(di)); // OFFSET_IN, OFFSET_OUT
        pb.mthd(kM2mf, to_linear ? 0x0218 : 0x0234, (y + done) << 16 | x_bytes); // TILING_POSITION_IN / OUT
        pb.mthd(kM2mf, 0x031c, line_bytes, n, (1 << 8) | 1, 0); // LINE_LENGTH_IN, LINE_COUNT, FORMAT, BUFFER_NOTIFY
        done += n;
    }
}

// Block-linear level l of a TexMip copy: rows of 64-byte GOB width, 4-row GOB height (Mesa tile mode 0). BC
// levels count rows and columns of 4x4 blocks (Mesa nv50_miptree_init_layout_tiled, util_format_get_nblocks).
uint64_t mip_level_bytes(uint32_t w, uint32_t h, uint32_t bpp, uint32_t l, uint32_t blk) {
    const uint32_t bx = (mip(w, l) + blk - 1) / blk, by = (mip(h, l) + blk - 1) / blk;
    return uint64_t{align_up(bx * bpp, 64)} * align_up(by, 4);
}

// The block-linear copy of a mip chain, made by the 2D engine with the raw format of the texel size
// (Mesa nv50_2d_format) and kept until a source level changes. Levels whose pitch or base does not suit
// a 2D pitch source are copied row by row. 3D levels hold mip(depth, l) slices one GOB deep each, a slice
// every level size (Mesa nv50_mt_zslice_offset with tile depth 1); the source slices are tightly packed.
// Layers (cube map faces) each hold their own chain, layer_stride apart: the chain size aligned to the
// tile size of level 0 (Mesa nv50_miptree_init_layout_tiled, 64x4 bytes for tile mode 0).
TexMip* mip_chain(Device& d, const uint64_t* lvl, uint32_t levels, uint32_t w, uint32_t h, uint32_t depth, uint32_t bpp,
                  uint64_t span, uint8_t zeta, uint32_t layers, uint32_t blk) {
    Accel& a = *d.accel;
    // BC blocks and wide texels are copied as the 4-byte texels of their bytes: the layout counts bytes, the copy
    // stays exact and needs no 2D float format (16-byte RGBA32_FLOAT copies trap DATA_ERROR on the G86)
    const uint32_t cb = blk > 1 || bpp > 4 ? 4u : bpp, fmt = raw_2d_fmt(cb);
    if (!fmt || !levels || levels > abi::kMaxTexLevels || !depth || !layers || (blk > 1 && bpp % 4)) return nullptr;
    for (uint32_t l = 0; l < levels; ++l)
        if (lvl[l] & (cb - 1)) return nullptr; // cb is a power of two (fmt)
    TexMip* m = nullptr;
    for (TexMip& o : a.mips)
        if (o.key == lvl[0] && o.w == w && o.h == h && o.d == depth && o.bpp == bpp && o.levels == levels &&
            o.zeta == zeta && o.layers == layers && o.blk == blk)
            m = &o;
    if (!m) {
        TexMip n;
        n.key = lvl[0], n.w = w, n.h = h, n.d = depth, n.bpp = bpp, n.levels = levels, n.span = span, n.zeta = zeta;
        n.layers = layers, n.blk = blk;
        uint64_t bytes = 0;
        for (uint32_t l = 0; l < levels; ++l) bytes += mip_level_bytes(w, h, bpp, l, blk) * mip(depth, l);
        n.layer_stride = (bytes + 255) & ~uint64_t{255};
        bytes = n.layer_stride * layers;
        while (!(n.mem = d.alloc(d.gpu_heap, bytes, 0x10000)))
            if (!evict_oldest(d)) return nullptr;
        if (!a.mips.push(n)) {
            d.gpu_heap.release(n.mem.vram, n.mem.size);
            return nullptr;
        }
        m = &a.mips[a.mips.size() - 1];
    }
    for (uint32_t f = 0; f < layers && !m->valid; ++f) {
        uint64_t off = f * m->layer_stride;
        for (uint32_t l = 0; l < levels; ++l) {
            // lw copy texels of cb bytes per row, lh rows
            const uint32_t lw = (mip(w, l) + blk - 1) / blk * bpp / cb, lh = (mip(h, l) + blk - 1) / blk, pitch = lw * cb;
            for (uint32_t z = 0; z < mip(depth, l); ++z, off += mip_level_bytes(w, h, bpp, l, blk)) {
                const uint64_t base = lvl[l] + (uint64_t{f} * mip(depth, l) + z) * pitch * lh;
                const Surf2d dst{tex_mip_va(*m) + off, 0, lw, lh, true, fmt};
                if (zeta_m2mf(zeta)) {
                    Pb pb(d, m2mf_tiled_words(lh));
                    if (!pb.ok()) return nullptr;
                    m2mf_tiled(pb, dst.va, pitch, lh, 0, 0, kVmBase + base, pitch, pitch, lh, false);
                    continue;
                }
                if (!(pitch & 63) && !(base & 0xff)) {
                    Pb pb(d, kCopyWords);
                    if (!pb.ok()) return nullptr;
                    copy_rect(pb, dst, {kVmBase + base, pitch, lw, lh, false, fmt}, 0, 0, 0, 0, lw, lh);
                    continue;
                }
                for (uint32_t y = 0; y < lh; ++y) {
                    const uint64_t src = base + uint64_t{y} * pitch, sb = src & ~uint64_t{0xff};
                    Pb pb(d, kCopyWords);
                    if (!pb.ok()) return nullptr;
                    copy_rect(pb, dst, {kVmBase + sb, 262144, cb > 4 ? 262144 / cb : 65536u, 1, false, fmt}, 0, y,
                              static_cast<uint32_t>(src - sb) / cb, 0, lw, 1);
                }
            }
        }
        if (f + 1 == layers) m->valid = true;
    }
    m->last_use = next_seq(d);
    return m;
}

// Colour copies only: scanout and gpu-srv's colour reads need the pitch surface, the depth BO is read only
// through resolve() before CPU access, software fallbacks and overlapping 2D work.
void resolve_colour(Device& d, uint64_t vram, uint64_t bytes) {
    Accel* a = d.accel;
    if (!a) return;
    for (size_t i = 0; i < a->cs.size(); ++i) {
        CSurf& c = a->cs[i];
        if (c.active && (!bytes || (c.key < vram + bytes && vram < c.key + csurf_span(c))))
            (void)resolve_one(d, c);
    }
}

void resolve(Device& d, uint64_t vram, uint64_t bytes) {
    Accel* a = d.accel;
    if (!a) return;
    auto hit = [&](uint64_t key, uint64_t len) { return !bytes || (key < vram + bytes && vram < key + len); };
    for (size_t i = 0; i < a->cs.size(); ++i) {
        CSurf& c = a->cs[i];
        if (c.active && hit(c.key, csurf_span(c))) (void)resolve_one(d, c);
    }
    for (size_t i = 0; i < a->zs.size(); ++i) {
        ZSurf& z = a->zs[i];
        if (z.active && hit(z.key, zeta_span(z))) (void)zeta_resolve_one(d, z);
    }
}

// Draws the pending Gouraud batch.

void batch_flush(Device& d) {
    Accel* a = d.accel;
    if (!a || !a->batch.size()) return;
    const Draw dr = gouraud_draw(*a);
    if (!draw(d, dr)) d.log("accel3d: Gouraud batch dropped, triangles ", dr.tris);
    a->batch.clear();
}

// Rasterizer, vertex fetch and clip state the fixed-function draws rely on (also restored by pipe_leave).
void emit_fixed_defaults(Pb& pb) {
    pb.mthd(k3d, mProvokingLast, 1);
    pb.mthd(k3d, mTwoSide, 0);
    pb.mthd(k3d, mLineWidth, fu(1.0f));
    pb.mthd(k3d, mLineSmooth, 0);
    pb.mthd(k3d, mLineStipple, 0);
    pb.mthd(k3d, mPointSize, fu(1.0f));
    pb.mthd(k3d, mPointSprite, 0);
    pb.mthd(k3d, mPointSmooth, 0);
    pb.mthd(k3d, mPolyModeFront, 0x1b02, 0x1b02, 0); // FILL, FILL, POLYGON_SMOOTH off
    pb.mthd(k3d, mCullEnable, 0, 0x0901, 0x0405);   // off, CCW, BACK
    pb.mthd(k3d, mPolyStipple, 0);
    pb.mthd(k3d, mPolyOffsetPoint, 0, 0, 0);
    pb.mthd(k3d, mDepthClipNegZ, 0);
    pb.mthd(k3d, mPixelCenterInteger, 0);
    pb.mthd(k3d, mShadeModel, 0x1d01);
    pb.mthd(k3d, mClipDistanceEnable, 0);
    pb.mthd(k3d, mPrimRestart, 0);
    pb.mthd(k3d, mStrmoutEnable, 0);
    pb.mthd(k3d, mMsEnable, 0);
    for (uint32_t i = 0; i < 16; ++i) pb.mthd(k3d, mVtxAttrib + i * 4, kAttrConst);
    pb.hdr(k3d, mVtxPerInstance, 16);
    for (uint32_t i = 0; i < 16; ++i) pb.word(0);
    for (uint32_t i = 0; i < 16; ++i) pb.mthd(k3d, mVtxFetch + i * 16, 0);
}

bool accel3d_init(Device& d) {
    auto* a = gpu::make<Accel>();
    if (!a) return d.fail("accel3d: no memory");
    d.accel = a;
    if (!a->tex_seq.resize(kTexAccel)) return d.fail("accel3d: no memory");
    for (uint32_t i = 0; i < kTexAccel; ++i) a->tex_seq[i] = 0;
    // nv50_screen_create: TPs = popcount(0x1540 & 0xffff), MPs per TP = popcount(0x1540 & 0x0f000000)
    const uint32_t units = d.mmio.rd(0x001540);
    a->tps = static_cast<uint32_t>(__builtin_popcount(units & 0xffff));
    a->mps = static_cast<uint32_t>(__builtin_popcount(units & 0x0f000000));
    if (!a->tps || !a->mps) return d.fail("accel3d: no shader units in 0x1540");
    uint32_t tp2 = 1;
    while (tp2 < a->tps) tp2 <<= 1;
    const uint64_t stack = uint64_t{tp2} * a->mps * 32 * 64 * 8;            // STACK_WARPS_ALLOC x 64 x 8
    a->code[0] = d.alloc(d.cpu_heap, kCodeStage, 0x10000);
    a->code[1] = d.alloc(d.cpu_heap, kCodeStage, 0x10000);
    a->txc = d.alloc(d.cpu_heap, 0x20000, 0x1000);
    a->cb = d.alloc(d.cpu_heap, kCbStages * kCbStageBytes, 0x10000);
    a->tp2 = tp2;
    a->tls = d.alloc(d.gpu_heap, tls_bytes(*a, a->tls_thread), 0x10000);
    a->stack = d.alloc(d.gpu_heap, stack, 0x10000);
    if (!a->code[0] || !a->code[1] || !a->txc || !a->cb || !a->tls || !a->stack || !a->vtx.init(d, d.cpu_heap, kVtxSegShift, kVtxSegs))
        return d.fail("accel3d: no vram");
    if (!a->code_heap[0].init(kCodeBias, kCodeStage) || !a->code_heap[1].init(kCodeBias, kCodeStage))
        return d.fail("accel3d: code heap");
    d.vfill(a->txc);
    d.vfill(a->cb);
    const char* before = d.status;
    if (!init_classes(d)) return d.fail("accel3d: 3d init failed");
    if (!pipe_init(d)) return false;
    gr_poll_errors(d);
    fifo_poll_errors(d);
    if (d.status != before) return false;
    d.log("accel3d: 3D class ", d.chip->cls_3d, " TPs/MPs ", uint64_t{a->tps} << 8 | a->mps);
    if (!self_test(d)) return false;
    cp_start(d);
    return true;
}

namespace {

// Byte range of rows [0, y + h) of a pitch surface at a gpu-srv VRAM offset; false when outside VRAM.
bool surf_range(Device& d, uint32_t off, uint32_t pitch_px, uint32_t y, uint32_t h, uint64_t& vram, uint64_t& bytes) {
    bytes = (uint64_t{y} + h) * pitch_px * 4;
    return bytes && to_vram(d, off, bytes, vram);
}

void resolve_surf(Device& d, uint32_t off, uint32_t pitch_px, uint32_t y, uint32_t h) {
    uint64_t vram, bytes;
    batch_flush(d);
    if (surf_range(d, off, pitch_px, y, h, vram, bytes)) resolve(d, vram, bytes);
    else resolve(d);
}

// As resolve_surf, for a pitch range the 2D engine writes next.
void write_surf(Device& d, uint32_t off, uint32_t pitch_px, uint32_t y, uint32_t h) {
    uint64_t vram, bytes;
    resolve_surf(d, off, pitch_px, y, h);
    if (surf_range(d, off, pitch_px, y, h, vram, bytes)) csurf_dirty(d, vram, bytes);
    else csurf_dirty(d);
}

// Solid fill of the block-linear colour copy, ordered against 3D work.
bool fill_block(Device& d, CSurf& c, uint32_t x, uint32_t y, uint32_t w, uint32_t h, uint32_t rgb) {
    Pb pb(d, 30);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mSerialize, 0);
    surf2d(pb, k2dDstFormat, block_of(c));
    pb.mthd(k2d, 0x0580, 4, kFmtBgra8, rgb); // DRAW_SHAPE rects, DRAW_COLOR_FORMAT, DRAW_COLOR
    pb.mthd(k2d, 0x0600, x, y, x + w, y + h); // DRAW_POINT32_X/Y(0), (1)
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k3d, mSerialize, 0);
    c.last_use = next_seq(d);
    return true;
}

bool fill_2d(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
             uint32_t rgb) {
    Device& d = dev(self);
    batch_flush(d);
    // A current colour copy, or one the fill overwrites completely, takes the fill and skips a copy each way.
    uint64_t vram;
    CSurf* fc = to_vram(d, dst, 4, vram) ? csurf_find(*d.accel, vram, pitch_px * 4) : nullptr;
    if (!csurf_unwide(d, fc)) return false;
    if (CSurf* c = fc) {
        const bool full = !x && !y && w == c->w && h == c->h;
        if (uint64_t{x} + w <= c->w && uint64_t{y} + h <= c->h && (c->active || full)) {
            if ((c = csurf_acquire(d, vram, pitch_px * 4, c->w, c->h, full)) && fill_block(d, *c, x, y, w, h, rgb))
                return true;
        }
    }
    write_surf(d, dst, pitch_px, y, h);
    return d.accel->fill_2d(self, dst, pitch_px, x, y, w, h, rgb);
}

bool blit_2d(FbDev* self, uint32_t dst, uint32_t src, uint32_t pitch_px, uint32_t dx, uint32_t dy, uint32_t sx,
             uint32_t sy, uint32_t w, uint32_t h) {
    Device& d = dev(self);
    write_surf(d, dst, pitch_px, dy, h);
    resolve_surf(d, src, pitch_px, sy, h);
    return d.accel->blit_2d(self, dst, src, pitch_px, dx, dy, sx, sy, w, h);
}

bool mono_2d(FbDev* self, uint32_t dst, uint32_t pitch_px, uint32_t x, uint32_t y, uint32_t w, uint32_t h,
             uint32_t fg, uint32_t bg, const uint8_t* bits, size_t len) {
    Device& d = dev(self);
    write_surf(d, dst, pitch_px, y, h);
    return d.accel->mono_2d(self, dst, pitch_px, x, y, w, h, fg, bg, bits, len);
}

// 2D formats of the texture formats (ARGB8888, RGB565, ARGB4444, ARGB1555); the 2D engine has no 4444.
bool tex_fmt2d(uint8_t tex_fmt, uint32_t& fmt, uint32_t& bpp) {
    static constexpr uint32_t kFmt[4] = {kFmtBgra8, 0xe8, 0, 0xe9}; // B5G6R5, BGR5_A1
    if (tex_fmt > 3 || !kFmt[tex_fmt]) return false;
    fmt = kFmt[tex_fmt], bpp = tex_fmt ? 2 : 4;
    return true;
}

// Colour rect into a texture with format conversion, one blit per row so flip_y needs no negative step.
bool hw_tex_copy(FbDev* self, uint32_t dst_off, uint32_t dst_pitch_px, uint32_t dst_h, uint8_t tex_fmt, uint32_t dx,
                 uint32_t dy, uint32_t src_off, uint32_t src_pitch_px, uint32_t src_h, uint32_t sx, uint32_t sy,
                 uint32_t w, uint32_t h, bool flip_y) {
    Device& d = dev(self);
    uint32_t fmt, bpp;
    uint64_t dv, sv;
    if (!w || !h || !tex_fmt2d(tex_fmt, fmt, bpp) || dst_pitch_px > kMaxDim || dst_h > kMaxDim ||
        src_pitch_px > kMaxDim || src_h > kMaxDim || !rect_ok(dst_pitch_px, dx, dy, w, h) ||
        uint64_t{dy} + h > dst_h || !rect_ok(src_pitch_px, sx, sy, w, h) || uint64_t{sy} + h > src_h ||
        !to_vram(d, dst_off, uint64_t{dst_pitch_px} * dst_h * bpp, dv) ||
        !to_vram(d, src_off, uint64_t{src_pitch_px} * src_h * 4, sv))
        return false;
    batch_flush(d);
    csurf_dirty(d, dv, uint64_t{dst_pitch_px} * dst_h * bpp);
    // A current block-linear colour copy is the up to date source; the pitch surface otherwise.
    CSurf* c = csurf_find(*d.accel, sv, src_pitch_px * 4);
    if (!csurf_unwide(d, c)) return false;
    const Surf2d src = c && c->active ? block_of(*c) : Surf2d{kVmBase + sv, src_pitch_px * 4, src_pitch_px, src_h, false};
    const Surf2d dst{kVmBase + dv, dst_pitch_px * bpp, dst_pitch_px, dst_h, false, fmt};
    constexpr uint32_t kRowsPerPb = 64;
    for (uint32_t r0 = 0; r0 < h; r0 += kRowsPerPb) {
        const uint32_t n = h - r0 < kRowsPerPb ? h - r0 : kRowsPerPb;
        Pb pb(d, 40 + n * 9);
        if (!pb.ok()) return false;
        pb.mthd(k3d, mSerialize, 0);
        surf2d(pb, k2dDstFormat, dst);
        surf2d(pb, k2dDstFormat + 0x30, src);
        pb.mthd(k2d, mSerialize, 0);
        pb.mthd(k2d, 0x088c, 0); // BLIT_CONTROL: point sampling
        pb.mthd(k2d, 0x08b0 + 0x10, 0, 1, 0, 1, 0); // BLIT_DU_DX, BLIT_DV_DY: 1.0, SRC_X_FRACT
        for (uint32_t r = r0; r < r0 + n; ++r) {
            pb.mthd(k2d, 0x08b0, dx, dy + r, w, 1);
            pb.mthd(k2d, 0x08b0 + 0x24, sx, 0, sy + (flip_y ? h - 1 - r : r)); // SRC_X_INT, SRC_Y_FRACT, SRC_Y_INT
        }
        pb.mthd(k2d, mSerialize, 0);
        pb.mthd(k3d, mSerialize, 0);
    }
    if (c) c->last_use = next_seq(d);
    return true;
}

// Half-size mip level: a bilinear blit with centre origin. Positions address texel centres (g80_state.h blit_axis):
// pixel i reads at step * i + step / 2 - 0.5, so 2:1 averages each 2x2 block; NPOT steps are 32.32 fixed point.
bool hw_tex_downsample(FbDev* self, uint32_t dst_off, uint32_t src_off, uint32_t w, uint32_t h, uint8_t tex_fmt) {
    Device& d = dev(self);
    uint32_t fmt, bpp;
    uint64_t dv, sv;
    const uint32_t dw = w > 1 ? w / 2 : 1, dh = h > 1 ? h / 2 : 1;
    if ((w < 2 && h < 2) || w > kMaxDim || h > kMaxDim || !tex_fmt2d(tex_fmt, fmt, bpp) ||
        !to_vram(d, dst_off, uint64_t{dw} * dh * bpp, dv) || !to_vram(d, src_off, uint64_t{w} * h * bpp, sv))
        return false;
    // 2D pitch surfaces need 64-byte pitches and 256-byte aligned bases (as tex_pad); small levels stay on the CPU
    if (((dw * bpp) | (w * bpp)) & 63 || (dv | sv) & 0xff) return false;
    batch_flush(d);
    csurf_dirty(d, dv, uint64_t{dw} * dh * bpp);
    Pb pb(d, 41);
    if (!pb.ok()) return false;
    pb.mthd(k3d, mSerialize, 0);
    surf2d(pb, k2dDstFormat, {kVmBase + dv, dw * bpp, dw, dh, false, fmt});
    surf2d(pb, k2dDstFormat + 0x30, {kVmBase + sv, w * bpp, w, h, false, fmt});
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k2d, 0x088c, 0x10); // BLIT_CONTROL: bilinear, centre origin
    const uint64_t du = nv::g80::step_32_32(w, dw, false), dv_dy = nv::g80::step_32_32(h, dh, false);
    const uint64_t ox = (du >> 1) - (1ull << 31), oy = (dv_dy >> 1) - (1ull << 31);
    pb.mthd(k2d, 0x08b0, 0, 0, dw, dh, static_cast<uint32_t>(du), static_cast<uint32_t>(du >> 32),
            static_cast<uint32_t>(dv_dy), static_cast<uint32_t>(dv_dy >> 32), static_cast<uint32_t>(ox),
            static_cast<uint32_t>(ox >> 32), static_cast<uint32_t>(oy), static_cast<uint32_t>(oy >> 32));
    pb.mthd(k2d, mSerialize, 0);
    pb.mthd(k3d, mSerialize, 0);
    return true;
}

// Upload counters per kStatFlips scanout flips (writes of the interval, not averaged)
void stage_stats(Device& d) {
    constexpr uint32_t kStatFlips = 256;
    Staging::Stats& s = d.stage.stats;
    if (++s.flips < kStatFlips) return;
    if (s.writes || s.tex || s.tex_bar1 || s.waits) {
        d.log("stage: flips ", s.flips, " pipe writes ", s.writes);
        d.log("stage:  bar1 ", s.bar1, " staged ", s.staged);
        d.log("stage:  staged bytes ", s.staged_bytes, " tex ", s.tex);
        if (s.tex_bar1) d.log("stage:  tex bar1 ", s.tex_bar1);
        d.log("stage:  slot waits ", s.waits, " pgraph idle waits ", s.idle_waits);
        if (s.grown) d.log("stage:  grown by ", s.grown, " allocations, slots ", d.stage.slots.size());
        if (s.shrunk) d.log("stage:  shrunk ", s.shrunk, " times");
    }
    s = {};
}

bool set_scanout(FbDev* self, uint32_t off, bool vsync) {
    Device& d = dev(self);
    stage_stats(d);
    stage_shrink(d);
    batch_flush(d);
    uint64_t sv;
    if (!to_vram(d, off, d.base.fb_bytes, sv)) return false;
    // A current colour copy is scanned out as it is once its rendering is done, sparing the resolve.
    CSurf* c = csurf_find(*d.accel, sv, d.base.pitch);
    if (c && c->b128) c = nullptr; // written back by resolve_colour below
    if (c && (c->active || c->clean) && c->w >= d.base.width && c->h >= d.base.height) {
        wait_seq(d, c->last_use);
        if (nv::disp_flip(d, c->mem.vram, (c->w + 15) / 16, vsync)) return true;
    }
    resolve_colour(d, sv, d.base.fb_bytes);
    return d.accel->set_scanout(self, off, vsync);
}

} // namespace

namespace {

// Removes the entries of v overlapping [vram, vram + bytes) once the GPU is done with them, without resolving.
template <class T, class Span> void drop_range(Device& d, gpu::Vec<T>& v, Mem T::*mem, uint64_t vram, uint64_t bytes,
                                               Span span) {
    for (size_t i = 0; i < v.size();) {
        T& e = v[i];
        if (e.key >= vram + bytes || vram >= e.key + span(e)) {
            ++i;
            continue;
        }
        wait_seq(d, e.last_use);
        d.gpu_heap.release((e.*mem).vram, (e.*mem).size);
        for (size_t k = i + 1; k < v.size(); ++k) v[k - 1] = v[k];
        v.pop();
    }
}

// A freed BO takes its colour, depth and texture copies along: a new BO at its address starts without them.
void hw_vram_free(FbDev* self, uint64_t vram_off, uint64_t bytes) {
    Device& d = dev(self);
    Accel& a = *d.accel;
    uint64_t vram;
    if (!to_vram(d, vram_off, bytes, vram)) return;
    batch_flush(d);
    for (CSurf& c : a.cs)
        if (c.key < vram + bytes && vram < c.key + csurf_span(c) && scanned(d, c))
            (void)nv::disp_flip(d, d.scanout_vram, 0, false);
    // a shown colour BO in the driver layout (color_show)
    if (d.disp && d.disp->blocks && d.disp->surf >= vram && d.disp->surf < vram + bytes)
        (void)nv::disp_flip(d, d.scanout_vram, 0, false);
    drop_range(d, a.cs, &CSurf::mem, vram, bytes, [](const CSurf& c) { return csurf_span(c); });
    drop_range(d, a.zs, &ZSurf::shadow, vram, bytes, [](const ZSurf& z) { return zeta_span(z); });
    drop_range(d, a.pads, &TexPad::mem, vram, bytes, [](const TexPad& p) { return uint64_t{p.w} * p.bpp * p.h; });
    drop_range(d, a.mips, &TexMip::mem, vram, bytes, [](const TexMip& m) { return m.span; });
}

// Tokens for retiring BO ranges: a staging report after 2D and 3D serialize, written once the engines finished
// the queued work (a channel fence passes when PFIFO handed it on); 0 without staging
uint64_t hw_fence(FbDev* self) {
    Device& d = dev(self);
    batch_flush(d);
    if (!stage_map(d)) return 0;
    const uint32_t seq = stage_fence(d, true);
    if (seq) push_kick(d);
    return seq;
}

bool hw_fence_passed(FbDev* self, uint64_t token) { return report_done(dev(self), static_cast<uint32_t>(token)); }

// Waits for the queued work without hw_wait_idle's write-back of every active copy: only copies of the freed
// range go, unresolved, and the rest keep rendering
void hw_vram_retire(FbDev* self, uint64_t vram_off, uint64_t bytes) {
    Device& d = dev(self);
    batch_flush(d);
    (void)gr_drain(d);
    hw_vram_free(self, vram_off, bytes);
}

} // namespace

bool accel3d_scanout_copy(Device& d, uint64_t copy, uint64_t& key, uint32_t& pitch) {
    if (!d.accel) return false;
    for (const CSurf& c : d.accel->cs)
        if (c.mem.vram == copy && !c.b128) return key = c.key, pitch = c.pitch, true;
    return false;
}

void accel3d_hook_scanout(Device& d) {
    FbDev& b = d.base;
    if (!b.hw_3d_accel || !b.hw_set_scanout || b.hw_set_scanout == set_scanout) return;
    d.accel->set_scanout = b.hw_set_scanout;
    b.hw_set_scanout = set_scanout;
}

void accel3d_lost(Device& d) {
    FbDev& b = d.base;
    if (d.accel) {
        Accel& a = *d.accel;
        a.batch.clear();
        if (d.disp && d.disp->blocks) (void)nv::disp_flip(d, d.scanout_vram, 0, false); // colour copies go away
        for (size_t i = 0; i < a.cs.size(); ++i) d.gpu_heap.release(a.cs[i].mem.vram, a.cs[i].mem.size);
        a.cs.clear(); // unresolved 3D rendering is lost with the channel
        for (const TexPad& p : a.pads) d.gpu_heap.release(p.mem.vram, p.mem.size);
        a.pads.clear();
        for (const TexMip& m : a.mips) d.gpu_heap.release(m.mem.vram, m.mem.size);
        a.mips.clear();
        if (b.hw_fill_rect == fill_2d) b.hw_fill_rect = a.fill_2d;
        if (b.hw_blit_2d == blit_2d) b.hw_blit_2d = a.blit_2d;
        if (b.hw_blit_mono1bpp == mono_2d) b.hw_blit_mono1bpp = a.mono_2d;
        if (b.hw_set_scanout == set_scanout) b.hw_set_scanout = a.set_scanout;
    }
    if (!b.hw_3d_accel) return;
    b.hw_3d_accel = b.hw_dual_tex = b.hw_warp1 = b.hw_tex16 = b.hw_stencil = b.hw_depth24 = b.hw_tex_any = false;
    b.hw_flush = nullptr;
    b.hw_vram_free = nullptr;
    b.hw_vram_retire = nullptr;
    b.hw_fence = nullptr;
    b.hw_fence_passed = nullptr;
    b.hw_sync_read = nullptr;
    b.hw_read_rect = nullptr;
    b.hw_upload_tex = nullptr;
    b.hw_upload_tex16 = nullptr;
    b.hw_tex_copy = nullptr;
    b.hw_tex_downsample = nullptr;
    b.hw_clear_z16 = nullptr;
    b.hw_clear_z24s8 = nullptr;
    b.hw_draw_gouraud_tri = nullptr;
    b.hw_draw_tex_tris_f = nullptr;
    b.hw_draw_dual_tex_tris_f = nullptr;
    b.hw_set_3d_state = nullptr;
    b.hw_set_alpha_func = nullptr;
    b.hw_set_fog = nullptr;
    b.hw_set_stencil = nullptr;
    b.hw_set_z_format = nullptr;
    b.hw_set_tex_meta = nullptr;
    b.pipe_caps = nullptr;
    b.pipe_shader_create = nullptr;
    b.pipe_shader_destroy = nullptr;
    b.pipe_draw = nullptr;
    b.pipe_draw_supported = nullptr;
    b.pipe_clear = nullptr;
    b.pipe_write = nullptr;
    b.hw_vram_clear = nullptr;
    b.pipe_copy = nullptr;
    b.pipe_blit = nullptr;
    b.pipe_tex_size = nullptr, b.pipe_zs_size = nullptr;
    b.pipe_tex_write = nullptr;
    b.pipe_tex_read = nullptr, b.pipe_tex_copy = nullptr;
    b.pipe_tex_views = false;
    b.pipe_query_create = nullptr; // pipe_query_destroy stays: gpu-srv still frees its objects
    b.pipe_query_begin = nullptr;
    b.pipe_query_end = nullptr; // pipe_query_result stays: results not collected yet are lost
    d.log("accel3d: channel lost, 3D acceleration disabled");
}

void accel3d_hook(Device& d) {
    FbDev& b = d.base;
    b.hw_3d_accel = true;
    b.hw_dual_tex = true;
    b.hw_warp1 = true;
    b.hw_tex_any = true; // pitch TICs take any size (narrow rows via TexPad), NPOT and mirror
    b.hw_tex16 = true;
    b.hw_stencil = true;
    b.hw_depth24 = true;
    b.hw_flush = hw_flush;
    b.hw_wait_idle = hw_wait_idle;
    b.hw_vram_free = hw_vram_free;
    b.hw_vram_retire = hw_vram_retire;
    b.hw_fence = hw_fence;
    b.hw_fence_passed = hw_fence_passed;
    b.hw_sync_read = hw_sync_read;
    b.hw_read_rect = hw_read_rect;
    b.hw_upload_tex = hw_upload_tex;
    b.hw_upload_tex16 = hw_upload_tex16;
    b.hw_tex_copy = hw_tex_copy;
    b.hw_tex_downsample = hw_tex_downsample;
    b.hw_clear_z24s8 = hw_clear_z24s8;
    b.hw_draw_gouraud_tri = hw_draw_gouraud_tri;
    b.hw_draw_tex_tris_f = hw_draw_tex_tris_f;
    b.hw_draw_dual_tex_tris_f = hw_draw_dual_tex_tris_f;
    b.hw_set_3d_state = hw_set_3d_state;
    b.hw_set_alpha_func = hw_set_alpha_func;
    b.hw_set_fog = hw_set_fog;
    b.hw_set_stencil = hw_set_stencil;
    b.hw_set_z_format = hw_set_z_format;
    b.hw_set_tex_meta = hw_set_tex_meta;
    Accel& a = *d.accel;
    if (b.hw_fill_rect) a.fill_2d = b.hw_fill_rect, b.hw_fill_rect = fill_2d;
    if (b.hw_blit_2d) a.blit_2d = b.hw_blit_2d, b.hw_blit_2d = blit_2d;
    if (b.hw_blit_mono1bpp) a.mono_2d = b.hw_blit_mono1bpp, b.hw_blit_mono1bpp = mono_2d;
    pipe_hook(d);
}

} // namespace fb::nvt
