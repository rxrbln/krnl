// VMware SVGA3D: the programmable pipe of gpu-srv on the DX context
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "common/mem.h"
#include "core/pipe.h"
#include "core/shader/fmath.h"
#include "drivers/vmware-svga/expand.h"
#include "drivers/vmware-svga/format.h"
#include "drivers/vmware-svga/sm4.h"
#include "drivers/vmware-svga/svga.h"

namespace fb::svga {

namespace P = gpu::pipe;
namespace S = gpu::shader;
using abi::PipeFmt;

// DX state objects and views by what defines them, so that equal state reuses one; w = id, then the body. In a hash
// map, and from the least recently used on per type (used: the draw stamp of the last use)
struct Obj {
    uint32_t type = 0, id = kInvalidId, sid = kInvalidId, hash = 0, used = 0;
    Obj* next = nullptr;                    // in its bucket
    Obj *older = nullptr, *newer = nullptr; // of its type
    gpu::Vec<uint32_t> w;
};

struct Shader;
struct Expand;
struct Variant {
    Sm4Key key;
    uint32_t shid = kInvalidId, used = 0;
    Mob mob;
    gpu::Vec<Sm4Var> outputs;
    Shader* owner = nullptr;
    Expand* ex = nullptr; // a shader of the driver, which goes with it
    Variant *older = nullptr, *newer = nullptr;
};

struct Shader {
    S::Module ir;
    gpu::Vec<Variant*> vars;
    Shader* inst = nullptr; // VS: a copy that passes the instance id on (kSm4InstVar)
};

// A geometry shader of the driver (expand.h) and the one variant of it
struct Expand {
    ExpandKey key;
    Shader sh;
};

// A least recently used list: oldest first
template <class T> struct Lru {
    T *oldest = nullptr, *newest = nullptr;
    uint32_t n = 0;
    void unlink(T* x) {
        (x->older ? x->older->newer : oldest) = x->newer;
        (x->newer ? x->newer->older : newest) = x->older;
        x->older = x->newer = nullptr, --n;
    }
    void push(T* x) {
        x->older = newest, x->newer = nullptr;
        (newest ? newest->newer : oldest) = x;
        newest = x, ++n;
    }
    void touch(T* x, uint32_t stamp) {
        x->used = stamp;
        if (x != newest) unlink(x), push(x);
    }
};

struct Px {
    IdPool ids[kCoCount];
    gpu::Vec<Obj*> buckets; // a power of two of them
    uint32_t nobjs = 0;
    Lru<Obj> lru[kCoCount];
    Lru<Variant> vlru;
    // Bounds of state objects per type and of shader variants, LRU-destroyed beyond: the D3D11 limit of 4096 state
    // objects of a type per device (D3D11_REQ_*_OBJECT_COUNT_PER_DEVICE); shaders bounded alike for their MOBs
    uint32_t obj_max[kCoCount], var_max = 4096;
    uint32_t stamp = 1; // advances with every draw command: what the next one uses is not destroyed
    uint32_t evicted = 0, evicted_expands = 0;
    // What the context binds, unbound before it is destroyed: element layout and the states by type, shaders and
    // samplers by stage (kShaderVs..kShaderCs -> 0..5)
    static constexpr uint32_t kShaderSlots = 6;
    uint32_t bound[kCoCount], bound_sh[kShaderSlots], bound_samp[kShaderSlots][kSm4Units];
    uint32_t bound_uav[kSm5Uavs];
    SysBo* ring = nullptr;
    Res *ring_cb = nullptr, *ring_vb = nullptr;
    uint32_t ring_at = 0;
    uint64_t half_seq[2] = {};
    bool sm41 = false, hw_stipple = false; // SVGA3D_DEVCAP_LINE_STIPPLE
    uint32_t ms_counts = 1;                // sample counts of multisampled surfaces, bit n for n
    float hw_line_width = 1.0f, hw_aa_line_width = 1.0f; // SVGA3D_DEVCAP_MAX_LINE_WIDTH, _MAX_AA_LINE_WIDTH
    gpu::Vec<Expand*> expands;
    uint32_t words_view = kInvalidId; // the ring's uints, the triangle words of the driver's GS (expand.h)
    // Stippled strips: the stream output buffers of the counts and scan passes, their views of uints, the stream
    // output definitions of the counting GS and the scan VS
    SysBo* scan_bo[2] = {};
    Res* scan_res[2] = {};
    uint32_t scan_view[2] = {kInvalidId, kInvalidId};
    bool so_on = false;       // stream output targets bound
    bool sm5 = false;         // SVGA3D_DEVCAP_SM5: gaps in stream output
    uint32_t draws = 0; // draw commands issued
    uint32_t fdrv[kSm4DriverVec4s * 4] = {}; // the FS's driver constants (large: not on the stack)
    // Surfaces bound to the context, unbound before they are destroyed
    uint32_t cb_sid[kShaderSlots][kSm4Units], vb_sid[P::kMaxVertexBuffers + 1], ib_sid = kInvalidId;
    P::Shader *clear_vs = nullptr, *clear_fs = nullptr; // the rectangle of masked and scissored clears
    // Scaled blits: nearest by result type and linear, of 2D and 2D array sources
    P::Shader *blit_vs = nullptr, *blit_fs[4][3] = {}; // by kind, then 2D, 2D array and 3D
    P::Shader* resolve_fs[3][4] = {};                   // by kind (float, uint, sint), then 2, 4, 8 or 16 samples
    Px() {
        for (auto& t : cb_sid) for (uint32_t& v : t) v = kInvalidId;
        for (uint32_t& v : vb_sid) v = kInvalidId;
        for (uint32_t& v : bound) v = kInvalidId;
        for (uint32_t& v : bound_sh) v = kInvalidId;
        for (auto& t : bound_samp) for (uint32_t& v : t) v = kInvalidId;
        for (uint32_t& v : bound_uav) v = kInvalidId;
        for (uint32_t t = 0; t < kCoCount; ++t) obj_max[t] = evictable(t) ? 4096u : ~0u;
    }
    static bool evictable(uint32_t t) {
        return t == kCoElementLayout || t == kCoBlendState || t == kCoDepthStencil || t == kCoRasterizerState || t == kCoSampler ||
               t == kCoStreamOutput;
    }
};

namespace {

constexpr uint32_t kRingBytes = 1u << 20, kRingAlign = 256;
constexpr uint32_t kConstSlot = P::kMaxVertexBuffers; // vertex buffer of the values of unbound attributes
// Buffers of every use but constants in one surface (Mesa's svga_resource_buffer_upload.c:304-321 combines them)
constexpr uint32_t kBufFlags = kSurfBindVertexBuffer | kSurfBindIndexBuffer | kSurfBindShaderResource | kSurfBindStreamOutput;
// Passes of a draw: rasterized; captured, its primitives written to stream output and counted by primitive queries
constexpr uint8_t kPassRaster = 1, kPassCapture = 2, kPassAll = 3;

uint32_t fb32(float f) { return __builtin_bit_cast(uint32_t, f); }
uint32_t b4(uint32_t a, uint32_t b, uint32_t c, uint32_t d) { return (a & 255) | (b & 255) << 8 | (c & 255) << 16 | d << 24; }
Px& px(SvgaDev& d) { return *d.gb.px; }

ResDesc buffer_desc(uint32_t bytes, uint32_t flags, uint32_t flags_hi = 0) {
    ResDesc r;
    r.fmt = kFmtBuffer, r.flags = flags, r.flags_hi = flags_hi, r.w = bytes;
    return r;
}

// V:180-356: the DXFMT devcap of a surface format, those follow the formats
uint32_t dxfmt(SvgaDev& d, uint32_t fmt) {
    const uint32_t i = fmt >= 1 && fmt <= 144 ? fmt + 99u : fmt >= 147 && fmt <= 151 ? fmt + 105u : 0u;
    return i && i < d.gb.devcaps.size() ? d.gb.devcaps[i] : 0u;
}

// Surface of a texture in the device's layout, one for sampling and drawing; depth formats sampled through views
ResDesc tex_desc(SvgaDev& d, const P::Texture& t) {
    ResDesc r;
    r.fmt = svga_fmt(t.fmt);
    if (!r.fmt) return r;
    using T = abi::PipeTexTarget;
    const bool depth = svga_depth_fmt(r.fmt);
    r.flags = kSurfBindShaderResource | (depth ? kSurfBindDepthStencil : 0u);
    if (!depth && (dxfmt(d, r.fmt) & kDxFmtColorTarget)) r.flags |= kSurfBindRenderTarget;
    r.w = t.width, r.h = t.height, r.levels = t.levels ? t.levels : 1;
    const abi::PipeTexTarget st = P::stored_target(t); // a view samples another target of the surface
    switch (st) {
    case T::k3D: r.depth = t.depth, r.flags |= kSurfVolume; break;
    case T::kCube: case T::kCubeArray: r.layers = t.depth, r.flags |= kSurfCubemap | (st == T::kCubeArray ? kSurfArray : 0u); break;
    case T::k1DArray: case T::k2DArray: case T::k2DMSArray: r.layers = t.depth, r.flags |= kSurfArray; break;
    case T::kBuffer: return buffer_desc(t.width * P::fmt_info(t.fmt).bytes, kSurfBindShaderResource);
    default: break;
    }
    if (st == T::k1D || st == T::k1DArray) r.h = 1;
    // Multisampled: one level of a 2D (array) surface at a sample count of the devcaps, a format with DXFMT_MULTISAMPLE
    if (t.samples > 1) {
        const bool ok = d.gb.px && (px(d).ms_counts & t.samples) && (dxfmt(d, r.fmt) & kDxFmtMultisample) && r.levels == 1 &&
                        (st == T::k2D || st == T::k2DArray || st == T::k2DMS || st == T::k2DMSArray);
        r.samples = t.samples, r.fmt = ok ? r.fmt : 0;
    }
    return r;
}

uint32_t pad16(uint32_t v) { return (v + kRingAlign - 1) & ~(kRingAlign - 1); }

// --- object tables ---

constexpr uint32_t kDestroyOf[kCoCount] = {kCmdDxDestroyRenderTargetView, kCmdDxDestroyDsView, kCmdDxDestroySrView,
                                           kCmdDxDestroyElementLayout, kCmdDxDestroyBlendState,
                                           kCmdDxDestroyDepthStencilState, kCmdDxDestroyRasterizerState,
                                           kCmdDxDestroySamplerState, kCmdDxDestroyStreamOutput, 0, kCmdDxDestroyShader,
                                           kCmdDxDestroyUaView};
constexpr uint32_t kDefineOf[kCoCount] = {kCmdDxDefineRenderTargetView, kCmdDxDefineDsView, kCmdDxDefineSrView,
                                          kCmdDxDefineElementLayout, kCmdDxDefineBlendState,
                                          kCmdDxDefineDepthStencilState, kCmdDxDefineRasterizerState,
                                          kCmdDxDefineSamplerState, kCmdDxDefineStreamOutput, 0, 0,
                                          kCmdDxDefineUaView};

constexpr uint32_t kSetOf[kCoCount] = {0, 0, 0, kCmdDxSetInputLayout, kCmdDxSetBlendState, kCmdDxSetDepthStencilState,
                                      kCmdDxSetRasterizerState, 0, kCmdDxSetStreamOutput, 0, 0, 0};

// Takes an object from the context: what binds it binds none from now on (vmwgfx scrubs bindings alike)
void unbind_obj(SvgaDev& d, const Obj& o) {
    Px& p = px(d);
    if (kSetOf[o.type] && p.bound[o.type] == o.id) {
        p.bound[o.type] = kInvalidId;
        if (o.type == kCoBlendState) (void)put3d(d, true, kCmdDxSetBlendState, kInvalidId, 0u, 0u, 0u, 0u, ~0u);
        else if (o.type == kCoDepthStencil) (void)put3d(d, true, kCmdDxSetDepthStencilState, kInvalidId, 0u);
        else (void)put3d(d, true, kSetOf[o.type], kInvalidId);
    }
    for (uint32_t t = 0; t < Px::kShaderSlots && o.type == kCoSampler; ++t)
        for (uint32_t u = 0; u < kSm4Units; ++u)
            if (p.bound_samp[t][u] == o.id)
                p.bound_samp[t][u] = kInvalidId, (void)put3d(d, true, kCmdDxSetSamplers, u, kShaderVs + t, kInvalidId);
    if (o.type == kCoUaView) {
        for (uint32_t u = 0; u < kSm5Uavs; ++u)
            if (p.bound_uav[u] == o.id) {
                p.bound_uav[u] = kInvalidId;
                const uint32_t body[2] = {u, kInvalidId};
                (void)put3dv(d, true, kCmdDxSetCsUaViews, body, 2);
            }
    }
}

void obj_destroy(SvgaDev& d, Obj* o) {
    Px& p = px(d);
    for (Obj** at = &p.buckets[o->hash & (p.buckets.size() - 1)]; *at; at = &(*at)->next)
        if (*at == o) {
            *at = o->next;
            break;
        }
    p.lru[o->type].unlink(o), --p.nobjs;
    unbind_obj(d, *o);
    (void)put3d(d, true, kDestroyOf[o->type], o->id);
    (o->type == kCoRtView ? d.gb.rt_views : p.ids[o->type]).give(o->id);
    usr::destroy(o);
}

// Room for one more object of an evictable type: its least recently used one goes unless the next draw uses it
void obj_evict(SvgaDev& d, uint32_t type) {
    Px& p = px(d);
    if (p.lru[type].n < p.obj_max[type]) return;
    Obj* o = p.lru[type].oldest;
    while (o && o->used == p.stamp) o = o->newer;
    if (o) obj_destroy(d, o), ++p.evicted;
}

bool obj_rehash(Px& p, uint32_t n) {
    gpu::Vec<Obj*> nb;
    if (!nb.resize(n)) return false;
    for (Obj*& b : nb) b = nullptr;
    for (Obj* o : p.buckets)
        for (Obj* nx; o; o = nx) nx = o->next, o->next = nb[o->hash & (n - 1)], nb[o->hash & (n - 1)] = o;
    p.buckets.swap(nb);
    return true;
}

// The id of an object of the type with this body (the words after the id), defined when new
uint32_t obj_get(SvgaDev& d, uint32_t type, const uint32_t* w, uint32_t n, uint32_t sid = kInvalidId) {
    Px& p = px(d);
    uint32_t h = 2166136261u ^ type;
    for (uint32_t i = 0; i < n; ++i) h = (h ^ w[i]) * 16777619u;
    if (!p.buckets.size() && !obj_rehash(p, 64)) return kInvalidId;
    for (Obj* o = p.buckets[h & (p.buckets.size() - 1)]; o; o = o->next)
        if (o->hash == h && o->type == type && o->w.size() == n + 1u && __builtin_memcmp(o->w.data() + 1, w, n * 4u) == 0)
            return p.lru[type].touch(o, p.stamp), o->id;
    if (p.nobjs >= p.buckets.size() && !obj_rehash(p, static_cast<uint32_t>(p.buckets.size() * 2))) return kInvalidId;
    if (Px::evictable(type)) obj_evict(d, type);
    Obj* o = usr::make<Obj>();
    if (!o) return kInvalidId;
    o->type = type, o->sid = sid, o->hash = h, o->used = p.stamp;
    if (!o->w.resize(n + 1u)) {
        usr::destroy(o);
        return kInvalidId;
    }
    __builtin_memcpy(o->w.data() + 1, w, n * 4u);
    o->id = type == kCoRtView ? d.gb.rt_views.take() : co_take(d, type);
    if (type == kCoRtView && o->id == kInvalidId) {
        if (cotable_grow(d, kCoRtView, d.gb.cotable[kCoRtView].data.bytes * 2u)) {
            d.gb.rt_views.limit = d.gb.cotable[kCoRtView].data.bytes / kCoEntryBytes[kCoRtView];
            o->id = d.gb.rt_views.take();
        }
    }
    o->w.data()[0] = o->id;
    if (o->id == kInvalidId || !put3dv(d, true, kDefineOf[type], o->w.data(), n + 1)) {
        if (o->id != kInvalidId) (type == kCoRtView ? d.gb.rt_views : p.ids[type]).give(o->id);
        usr::destroy(o);
        return kInvalidId;
    }
    Obj*& b = p.buckets[h & (p.buckets.size() - 1)];
    o->next = b, b = o, ++p.nobjs;
    p.lru[type].push(o);
    return o->id;
}

// Binds a state object or element layout to the context (unbind_obj takes it back); rest: the words after the id
bool bind_obj(SvgaDev& d, uint32_t type, uint32_t id, const uint32_t* rest = nullptr, uint32_t nrest = 0) {
    uint32_t body[8] = {id};
    if (nrest) __builtin_memcpy(body + 1, rest, nrest * 4u);
    px(d).bound[type] = id;
    return put3dv(d, true, kSetOf[type], body, 1 + nrest);
}

bool bind_shader(SvgaDev& d, uint32_t type, uint32_t shid) {
    Px& p = px(d);
    p.bound_sh[type - kShaderVs] = shid;
    return put3d(d, true, kCmdDxSetShader, shid, type);
}

// --- upload ring: constants, translated indices and the values of unbound attributes ---

// n bytes in the ring; the device takes them with UPDATE_GB_IMAGE before the commands that follow
uint8_t* ring_alloc(SvgaDev& d, uint32_t n, uint32_t& off) {
    Px& p = px(d);
    Gb& g = d.gb;
    constexpr uint32_t kHalf = kRingBytes / 2;
    n = pad16(n ? n : 1);
    if (n > kHalf) return nullptr;
    uint32_t at = p.ring_at % kRingBytes;
    if (at % kHalf + n > kHalf) at = (at / kHalf + 1) * kHalf % kRingBytes;
    if (at / kHalf != p.ring_at / kHalf || at < p.ring_at) {
        const uint32_t k = at / kHalf;
        p.half_seq[1 - k] = g.seq_last + 1u; // what used the half we leave is queued by now
        if (p.half_seq[k] > g.seq_done && !cb_wait(d, p.half_seq[k])) return nullptr;
    }
    off = at, p.ring_at = at + n;
    return p.ring->cpu + at;
}

bool ring_push(SvgaDev& d, Res* r, uint32_t off, uint32_t n) {
    // C:1263-1267 UPDATE_GB_IMAGE of a buffer: x and w in bytes
    return put3d(d, false, kCmdUpdateGbImage, r->sid, 0u, 0u, off, 0u, 0u, n, 1u, 1u);
}

// --- shaders ---

bool module_copy(const S::Module& in, S::Module& out) {
    return out.copy_header(in) && out.code.append(in.code.data(), in.code.size()) && !out.failed();
}

// A variant goes: unbound where the context binds it, out of the LRU (not yet in it while it is made)
void variant_free(SvgaDev& d, Variant* v) {
    Px& p = px(d);
    if (v->shid != kInvalidId) {
        for (uint32_t t = 0; t < Px::kShaderSlots; ++t)
            if (p.bound_sh[t] == v->shid) (void)bind_shader(d, kShaderVs + t, kInvalidId);
        (void)put3d(d, true, kCmdDxDestroyShader, v->shid);
        p.ids[kCoDxShader].give(v->shid);
    }
    if (v->mob.id != kInvalidId) mob_destroy(d, v->mob);
    if (v->owner) p.vlru.unlink(v);
    usr::destroy(v);
}

void expand_free(SvgaDev& d, Expand* e);

// Room for one more variant: the least recently used one goes unless the next draw uses it, a shader of the driver
// with it
void variant_evict(SvgaDev& d) {
    Px& p = px(d);
    if (p.vlru.n < p.var_max) return;
    Variant* v = p.vlru.oldest;
    while (v && v->used == p.stamp) v = v->newer;
    if (!v) return;
    ++p.evicted;
    if (Expand* e = v->ex) {
        ++p.evicted_expands;
        for (uint32_t i = 0; i < p.expands.size(); ++i)
            if (p.expands[i] == e) p.expands[i] = p.expands[p.expands.size() - 1], p.expands.pop();
        return expand_free(d, e);
    }
    gpu::Vec<Variant*>& vs = v->owner->vars;
    for (uint32_t i = 0; i < vs.size(); ++i)
        if (vs[i] == v) vs[i] = vs[vs.size() - 1], vs.pop();
    variant_free(d, v);
}

Variant* variant(SvgaDev& d, Shader& sh, const Sm4Key& key, Expand* ex = nullptr) {
    Px& p = px(d);
    for (Variant* v : sh.vars)
        if (v->key.same(key)) return p.vlru.touch(v, p.stamp), v;
    variant_evict(d);
    gpu::Vec<uint32_t> tok;
    Variant* v = usr::make<Variant>();
    if (!v || !v->key.copy(key) || !sh.vars.reserve(sh.vars.size() + 1)) return usr::destroy(v), nullptr;
    if (sm4_emit(sh.ir, key, tok, &v->outputs)) return usr::destroy(v), nullptr;
    const uint32_t bytes = static_cast<uint32_t>(tok.size() * 4u);
    v->shid = co_take(d, kCoDxShader);
    if (v->shid == kInvalidId || !mob_create(d, bytes, v->mob)) return variant_free(d, v), nullptr;
    for (size_t i = 0; i < tok.size(); ++i) {
        const uint32_t le = abi::cpu_to_le32(tok[i]);
        __builtin_memcpy(v->mob.data.cpu + i * 4u, &le, 4);
    }
    // D:1385-1405 the shader, then the MOB that holds its tokens
    const uint32_t type = sh.ir.stage == S::Stage::kVertex   ? kShaderVs
                        : sh.ir.stage == S::Stage::kGeometry ? kShaderGs
                        : sh.ir.stage == S::Stage::kCompute  ? kShaderCs
                                                             : kShaderPs;
    if (!put3d(d, true, kCmdDxDefineShader, v->shid, type, bytes) ||
        !put3d(d, true, kCmdDxBindShader, d.gb.cid, v->shid, v->mob.id, 0u))
        return variant_free(d, v), nullptr;
    (void)sh.vars.push(v);
    v->owner = &sh, v->ex = ex, v->used = p.stamp;
    p.vlru.push(v);
    return v;
}

P::Shader* shader_create(FbDev* self, const S::Module& ir) {
    SvgaDev& d = dev(self);
    const bool cs = ir.stage == S::Stage::kCompute;
    if (!d.gb.px || (ir.stage != S::Stage::kVertex && ir.stage != S::Stage::kGeometry && ir.stage != S::Stage::kFragment &&
                     (!cs || !px(d).sm5)))
        return nullptr;
    Shader* sh = usr::make<Shader>();
    if (!sh || !module_copy(ir, sh->ir)) return usr::destroy(sh), nullptr;
    // What SM4/SM5 cannot express fails here already; the variants differ only in what the state adds
    Sm4Key key;
    sm4_key_init(key);
    key.sm41 = px(d).sm41, key.sm5 = px(d).sm5;
    gpu::Vec<uint32_t> tok;
    if (sm4_emit(sh->ir, key, tok)) return usr::destroy(sh), nullptr;
    return reinterpret_cast<P::Shader*>(sh);
}

void shader_destroy(FbDev* self, P::Shader* p) {
    SvgaDev& d = dev(self);
    Shader* sh = reinterpret_cast<Shader*>(p);
    if (!sh) return;
    Shader* both[2] = {sh->inst, sh};
    for (Shader* x : both) {
        if (!x) continue;
        for (Variant* v : x->vars) variant_free(d, v);
        usr::destroy(x);
    }
}

// The VS with its instance id as the first instruction's output kSm4InstVar
Shader* inst_vs(Shader& vs) {
    if (vs.inst) return vs.inst;
    Shader* x = usr::make<Shader>();
    if (!x || !x->ir.copy_header(vs.ir)) return usr::destroy(x), nullptr;
    uint32_t in = ~0u;
    for (uint32_t i = 0; i < x->ir.inputs.size(); ++i)
        if (x->ir.inputs[i].sem == S::Sem::kInstanceId) in = i;
    if (in == ~0u) in = x->ir.input(S::Sem::kInstanceId);
    const uint32_t o = x->ir.output(kSm4InstVar.sem, kSm4InstVar.index, 0x1);
    x->ir.emit(S::Op::kMov, S::odst(o, 0x1), S::isrc(in, S::swz_rep(0)));
    if (!x->ir.code.append(vs.ir.code.data(), vs.ir.code.size()) || x->ir.failed()) return usr::destroy(x), nullptr;
    return vs.inst = x;
}

// --- surfaces of the state ---

Res* buffer_res(SvgaDev& d, const P::Mem& m, uint32_t flags, uint32_t& off, uint32_t flags_hi = 0) {
    SysBo* bo = m.size ? bo_at(d, m.vram, m.size) : nullptr;
    if (!bo) return nullptr;
    off = static_cast<uint32_t>(m.vram - bo->off);
    return res_get(d, *bo, buffer_desc(bo->bytes, flags, flags_hi));
}

Res* tex_res(SvgaDev& d, const P::Texture& t) {
    if (!t.driver_layout && !t.driver_zs) return nullptr;
    SysBo* bo = bo_at(d, t.mem.vram, t.mem.size ? t.mem.size : 1);
    const ResDesc desc = tex_desc(d, t);
    return bo && desc.fmt && bo->off == t.mem.vram ? res_get(d, *bo, desc) : nullptr;
}

// A render target: a colour BO in the device layout, or a level and layer of a texture in it
Res* target_res(SvgaDev& d, const P::Surface& s, uint32_t& level, uint32_t& layer) {
    level = layer = 0;
    if (s.tiling) {
        SysBo* bo = bo_at(d, s.mem.vram, s.mem.size ? s.mem.size : 1);
        const ResDesc desc = color_desc(d, s.fmt, s.width, s.height);
        return bo && desc.fmt && bo->off == s.mem.vram ? res_get(d, *bo, desc) : nullptr;
    }
    if (s.pitch && !s.driver_zs) return nullptr; // linear, the frame buffer in BAR 1 among them
    P::Texture t;
    t.mem = s.mem, t.fmt = s.fmt, t.target = s.target, t.width = s.tex_width, t.height = s.tex_height;
    t.depth = s.depth, t.levels = s.levels, t.driver_layout = !s.driver_zs, t.driver_zs = s.driver_zs, t.samples = s.samples;
    if (s.driver_zs) t.width = s.width, t.height = s.height, t.target = abi::PipeTexTarget::k2D, t.depth = 1, t.levels = 1;
    level = s.level, layer = s.layer;
    return tex_res(d, t);
}

uint32_t rtv(SvgaDev& d, const Res& r, uint32_t level, uint32_t layer, uint32_t layers = 1) {
    // D:939-947 dimension, then mip slice, first slice (of a volume: depth), slices
    const bool vol = r.desc.flags & kSurfVolume;
    const uint32_t w[] = {r.sid, r.desc.fmt, vol ? kResTexture3d : kResTexture2d, level, layer, layers};
    return obj_get(d, kCoRtView, w, 6, r.sid);
}

uint32_t dsv(SvgaDev& d, const Res& r, uint32_t level, uint32_t layer, uint32_t layers = 1) {
    const uint32_t w[] = {r.sid, r.desc.fmt, kResTexture2d, level, layer, layers, 0u};
    return obj_get(d, kCoDsView, w, 7, r.sid);
}

// Sampled formats of depth surfaces (T:226-254)
uint32_t view_fmt(uint32_t fmt) {
    switch (fmt) {
    case 80: return 81;  // D24_UNORM_S8_UINT -> R24_UNORM_X8
    case 76: return 131; // D32_FLOAT -> R32_FLOAT
    case 61: return 62;  // D32_FLOAT_S8X24_UINT -> R32_FLOAT_X8X24
    case 134: return 88; // D16_UNORM -> R16_UNORM
    default: return fmt;
    }
}

// elem: the first element of a buffer view; faces: a cube map as the 2D array of its faces
uint32_t srv(SvgaDev& d, const Res& r, const P::Texture& t, uint32_t elem = 0, bool faces = false) {
    using T = abi::PipeTexTarget;
    uint32_t dim = kResTexture2d, first = t.first_layer, layers = P::view_layers(t);
    switch (t.target) {
    case T::k1D: case T::k1DArray: dim = kResTexture1d; break;
    case T::k3D: dim = kResTexture3d, first = 0, layers = 1; break;
    case T::kCube: case T::kCubeArray: dim = faces ? kResTexture2d : kResTextureCube; break;
    case T::kBuffer: {
        const uint32_t n = t.width;
        const uint32_t w[] = {r.sid, svga_fmt(t.fmt), kResBuffer, elem, n, 0u, 0u}; // D:852-874 first element, count
        return obj_get(d, kCoSrView, w, 7, r.sid);
    }
    default: break;
    }
    const uint32_t top = r.desc.levels - 1, last = t.max_level < top ? t.max_level : top;
    const uint32_t base = t.base_level < r.desc.levels ? t.base_level : top;
    const uint32_t w[] = {r.sid, view_fmt(r.desc.fmt), dim, base, first, last >= base ? last - base + 1 : 1u, layers};
    return obj_get(d, kCoSrView, w, 7, r.sid);
}

uint32_t uav_buf(SvgaDev& d, const Res& r, uint32_t first_elem, uint32_t num_elems) {
    // D:1059-1067 SVGA3dCmdDXDefineUAView: sid, fmt=R32_TYPELESS, dim=BUFFER, desc={first, num, RAW, 0, 0}
    const uint32_t w[] = {r.sid, kFmtR32Typeless, kResBuffer, first_elem, num_elems, kUaBufferRaw, 0u, 0u};
    return obj_get(d, kCoUaView, w, 8, r.sid);
}

uint32_t wrap(abi::PipeWrap w) { // T:1020-1027
    switch (w) {
    case abi::PipeWrap::kRepeat: return 1;
    case abi::PipeWrap::kMirroredRepeat: return 2;
    case abi::PipeWrap::kClampToBorder: return 4;
    case abi::PipeWrap::kMirrorClampToEdge: return 5;
    default: return 3; // GL_CLAMP as clamp to edge (UNVERIFIED difference at the border with linear filtering)
    }
}

// Without mipmaps GL samples the base level and still minifies where the clamped LOD is above 0; D3D picks the nearest
// level of a LOD it clamps to [MinLOD, MaxLOD]: limits of at most a quarter keep level 0 and the sign of the LOD
float base_lod(float l) { return l > 0.25f ? 0.25f : l; }

uint32_t sampler(SvgaDev& d, const P::Sampler& s) {
    // D:1340-1356
    uint32_t filter = (s.mip == abi::PipeMipFilter::kLinear ? 1u : 0u) | (s.mag == abi::PipeFilter::kLinear ? 4u : 0u) |
                      (s.min == abi::PipeFilter::kLinear ? 16u : 0u);
    if (s.max_aniso > 1) filter |= 64u;
    if (s.compare != abi::kPipeNone) filter |= 128u;
    const bool nomip = s.mip == abi::PipeMipFilter::kNone;
    const uint32_t cmp = s.compare != abi::kPipeNone ? s.compare + 1u : 1u;
    const uint32_t w[] = {filter, b4(wrap(s.wrap[0]), wrap(s.wrap[1]), wrap(s.wrap[2]), 0), fb32(s.lod_bias),
                          b4(s.max_aniso > 16 ? 16 : s.max_aniso, cmp, 0, 0), fb32(s.border[0]), fb32(s.border[1]),
                          fb32(s.border[2]), fb32(s.border[3]), fb32(nomip ? base_lod(s.min_lod) : s.min_lod),
                          fb32(nomip ? base_lod(s.max_lod) : s.max_lod)};
    return obj_get(d, kCoSampler, w, 10);
}

// --- fixed-function state ---

uint32_t blend_factor(abi::PipeBlendFactor f) { // T:757-777
    using F = abi::PipeBlendFactor;
    switch (f) {
    case F::kZero: return 1;
    case F::kOne: return 2;
    case F::kSrcColor: return 3;
    case F::kOneMinusSrcColor: return 4;
    case F::kSrcAlpha: return 5;
    case F::kOneMinusSrcAlpha: return 6;
    case F::kDstAlpha: return 7;
    case F::kOneMinusDstAlpha: return 8;
    case F::kDstColor: return 9;
    case F::kOneMinusDstColor: return 10;
    case F::kSrcAlphaSaturate: return 11;
    case F::kConstColor: return 12;
    case F::kOneMinusConstColor: return 13;
    case F::kSrc1Color: return 14;
    case F::kOneMinusSrc1Color: return 15;
    case F::kSrc1Alpha: return 16;
    case F::kOneMinusSrc1Alpha: return 17;
    case F::kConstAlpha: return 18;
    case F::kOneMinusConstAlpha: return 19;
    }
    return 2;
}
// D3D11.1 logic ops (T:793-809) by GL order
constexpr uint8_t kLogicOps[16] = {0, 6, 12, 2, 13, 4, 10, 8, 9, 11, 5, 14, 3, 15, 7, 1};

uint32_t blend_state(SvgaDev& d, const P::State& st) {
    uint32_t w[1 + 3 * 8] = {};
    w[0] = b4(st.ms.alpha_to_coverage, 1, 0, 0);
    for (uint32_t i = 0; i < 8; ++i) {
        const P::Blend& b = st.blend[i < st.ncolor ? i : 0];
        // GL blends no integer targets (GL 4.6 section 17.3.6), D3D leaves it undefined
        const bool on = b.enable && !b.logic && !(i < st.ncolor && P::fmt_is_integer(st.color[i].fmt));
        auto eq = [](abi::PipeBlendEq e) { return static_cast<uint32_t>(e) + 1u; };
        w[1 + 3 * i] = b4(on, blend_factor(b.src_rgb), blend_factor(b.dst_rgb), eq(b.eq_rgb));
        w[2 + 3 * i] = b4(blend_factor(b.src_a), blend_factor(b.dst_a), eq(b.eq_a), b.color_mask & 15u);
        w[3 + 3 * i] = b4(b.logic, kLogicOps[static_cast<uint32_t>(b.logic_op) & 15u], 0, 0);
    }
    return obj_get(d, kCoBlendState, w, 25);
}

// The masks and front ops of fr, back ops of bk: the triangles of the driver's GS face either way (points and lines of
// the front), a pass of one face takes that face's stencil for both
uint32_t ds_state(SvgaDev& d, const P::State& st, const P::Stencil& fr, const P::Stencil& bk) {
    const P::DepthStencil& z = st.ds;
    auto f = [](abi::PipeCompare c) { return static_cast<uint32_t>(c) + 1u; };
    auto o = [](abi::PipeStencilOp s) { return static_cast<uint32_t>(s) + 1u; };
    const bool zs = st.zs.valid(), stencil = z.stencil && zs && P::fmt_has_stencil(st.zs.fmt);
    const uint32_t w[] = {b4(z.depth_test && zs, z.depth_write, f(z.depth_func), stencil), b4(1, 1, fr.mask, fr.writemask),
                          b4(o(fr.fail), o(fr.zfail), o(fr.zpass), f(fr.func)), b4(o(bk.fail), o(bk.zfail), o(bk.zpass), f(bk.func))};
    return obj_get(d, kCoDepthStencil, w, 4);
}

// Polygons take the first vertex whatever the convention: their triangles keep GL's order then
bool provoking_first(const P::Raster& r, abi::PipePrim prim) {
    return (r.flags & abi::kPipeRsFlatFirst) || prim == abi::PipePrim::kPolygon;
}

float line_max(const Px& p, const P::Raster& r) {
    return r.flags & abi::kPipeRsLineSmooth ? p.hw_aa_line_width : p.hw_line_width;
}

// GL's line width: rounded unless smooth, at least one
float hw_width(const P::Raster& r) {
    const float w = r.flags & abi::kPipeRsLineSmooth ? r.line_width : gpu::fmath::round_even(r.line_width);
    return w > 1.0f ? w : 1.0f;
}

// Lines as GL draws them on the device: width and stipple within the devcaps
bool hw_lines(const Px& p, const P::Raster& r) {
    return hw_width(r) <= line_max(p, r) && (!(r.flags & abi::kPipeRsLineStipple) || p.hw_stipple);
}

bool line_prim(abi::PipePrim p) {
    return p == abi::PipePrim::kLines || p == abi::PipePrim::kLineStrip || p == abi::PipePrim::kLineLoop;
}
bool tri_prim(abi::PipePrim p) { return p >= abi::PipePrim::kTriangles && p <= abi::PipePrim::kPolygon; }
bool split_prim(abi::PipePrim p) {
    return p == abi::PipePrim::kQuads || p == abi::PipePrim::kQuadStrip || p == abi::PipePrim::kPolygon;
}
bool adj_prim(abi::PipePrim p) { return p >= abi::PipePrim::kLinesAdj && p <= abi::PipePrim::kTriangleStripAdj; }

// What the rasterizer gets: strips of the GL program's GS, else the draw's primitives
abi::PipePrim raster_prim(const P::State& st, abi::PipePrim prim) {
    if (!st.gs) return prim;
    const S::GsPrim o = reinterpret_cast<const Shader*>(st.gs)->ir.gs_out;
    return o == S::GsPrim::kPoints ? abi::PipePrim::kPoints : o == S::GsPrim::kLines ? abi::PipePrim::kLineStrip
                                                                                       : abi::PipePrim::kTriangleStrip;
}

// The input primitive of a GS for a draw's (GL 4.6 section 11.3.1)
S::GsPrim gs_input(abi::PipePrim p) {
    using Q = abi::PipePrim;
    switch (p) {
    case Q::kPoints: return S::GsPrim::kPoints;
    case Q::kLines: case Q::kLineStrip: case Q::kLineLoop: return S::GsPrim::kLines;
    case Q::kLinesAdj: case Q::kLineStripAdj: return S::GsPrim::kLinesAdj;
    case Q::kTrianglesAdj: case Q::kTriangleStripAdj: return S::GsPrim::kTrianglesAdj;
    default: return S::GsPrim::kTriangles;
    }
}

bool writes(const S::Module& m, S::Sem s) {
    for (const S::Io& io : m.outputs)
        if (io.sem == s) return true;
    return false;
}
bool reads(const S::Module& m, S::Sem s) {
    for (const S::Io& io : m.inputs)
        if (io.sem == s) return true;
    return false;
}

// Points other than D3D10's single pixel, lines the device cannot draw as GL does and triangles in polygon mode point,
// or line where D3D's wireframe differs, go through a GS of the driver. mode: that of the faces drawn
uint8_t expansion(const Px& p, const P::State& st, abi::PipePrim prim, abi::PipePolyMode mode, const S::Module& vs,
                  const S::Module& fs) {
    const P::Raster& r = st.rs;
    if (prim == abi::PipePrim::kPoints) // D3D has no antialiased points
        return r.point_size > 1.0f || ((r.flags & abi::kPipeRsProgPointSize) && writes(vs, S::Sem::kPointSize)) ||
                       reads(fs, S::Sem::kPointCoord) || (r.flags & abi::kPipeRsPointSmooth) ? kExpandPoints : kExpandNone;
    if (tri_prim(prim)) {
        if (mode == abi::PipePolyMode::kPoint) return kExpandTriPoints;
        // D3D's wireframe draws every edge: GL's inner edges of split primitives and edge flags stay hidden
        return mode == abi::PipePolyMode::kLine && (split_prim(prim) || st.edge.on || !hw_lines(p, r)) ? kExpandTriLines
                                                                                                       : kExpandNone;
    }
    return line_prim(prim) && !hw_lines(p, r) ? kExpandLines : kExpandNone;
}

bool tri_expansion(uint8_t xk) { return xk == kExpandTriLines || xk == kExpandTriPoints; }

// expanded: triangles of the driver's GS, clipped by it already, all filled. Line width and stipple go to the device
// only as far as its devcaps offer them; the stipple factor is GL's - 1 (as Mesa's svga gives it, UNVERIFIED)
// cull: GL's, or that of a pass of one face
uint32_t rs_state(SvgaDev& d, const P::State& st, abi::PipePrim prim, bool expanded, abi::PipeCull cull) {
    const P::Raster& r = st.rs;
    const bool ms = (r.flags & abi::kPipeRsMultisample) != 0;
    if (expanded) {
        const uint32_t w[] = {b4(3, 1, 0, 0), 0u, 0u, 0u, b4(0, st.scissor_en, ms, 0), fb32(1.0f), 0u};
        return obj_get(d, kCoRasterizerState, w, 7);
    }
    const Px& p = px(d);
    using M = abi::PipePolyMode;
    const bool tri = prim >= abi::PipePrim::kTriangles && prim <= abi::PipePrim::kPolygon;
    const M mode = cull == abi::PipeCull::kFront ? r.poly_back : r.poly_front;
    const uint32_t fill = mode == M::kLine ? 2u : 3u;
    const uint32_t on = !tri ? (prim == abi::PipePrim::kPoints ? abi::kPipeRsOffsetPoint : abi::kPipeRsOffsetLine)
                             : mode == M::kLine ? abi::kPipeRsOffsetLine : abi::kPipeRsOffsetFill;
    const bool offset = r.flags & on;
    const uint32_t dcull = cull == abi::PipeCull::kFront ? 2u : cull == abi::PipeCull::kBack ? 3u : 1u;
    const int32_t units = offset ? static_cast<int32_t>(r.offset_units) : 0;
    const uint32_t w[] = {b4(fill, dcull, r.flags & abi::kPipeRsFrontCcw ? 1 : 0, provoking_first(r, prim) ? 0 : 1),
                          static_cast<uint32_t>(units), fb32(offset ? r.offset_clamp : 0.0f),
                          fb32(offset ? r.offset_factor : 0.0f),
                          b4(!(r.flags & abi::kPipeRsDepthClamp), st.scissor_en, ms, (r.flags & abi::kPipeRsLineSmooth) != 0),
                          fb32(hw_width(r) <= line_max(p, r) ? hw_width(r) : 1.0f),
                          (r.flags & abi::kPipeRsLineStipple) && p.hw_stipple
                              ? b4(1, r.line_factor - 1u, 0, 0) | uint32_t{r.line_pattern} << 16 : 0u};
    return obj_get(d, kCoRasterizerState, w, 7);
}

// --- index translation: what D3D10 lacks of GL's primitives, restart and 8-bit indices ---

struct Prims {
    uint32_t topo = 0;
    bool translate = false;
};

Prims topology(abi::PipePrim p) {
    using Q = abi::PipePrim;
    switch (p) {
    case Q::kPoints: return {kPrimPointList, false};
    case Q::kLines: return {kPrimLineList, false};
    case Q::kLineStrip: return {kPrimLineStrip, false};
    case Q::kTriangles: return {kPrimTriList, false};
    case Q::kTriangleStrip: return {kPrimTriStrip, false};
    case Q::kLineLoop: return {kPrimLineStrip, true};
    case Q::kTriangleFan: case Q::kQuads: case Q::kQuadStrip: case Q::kPolygon: return {kPrimTriList, true};
    case Q::kLinesAdj: return {kPrimLineListAdj, false};
    case Q::kLineStripAdj: return {kPrimLineStripAdj, false};
    case Q::kTrianglesAdj: return {kPrimTriListAdj, false};
    case Q::kTriangleStripAdj: return {kPrimTriStripAdj, false};
    default: return {0, false};
    }
}

// Lists of whole primitives from runs of vertices, GL's provoking vertex (GL 3.2 table 2.12) first or last in each as
// the rasterizer state takes it; quads split at the diagonal through it with the first vertex convention. Loops and
// strips stay strips cut at the all-ones index, their line stipple goes on over the segments
template <class Out> void expand(abi::PipePrim p, bool first, const uint32_t* v, uint32_t n, Out&& put) {
    using Q = abi::PipePrim;
    auto tri = [&](uint32_t a, uint32_t b, uint32_t c, uint32_t pv) { // positions in GL's winding, pv one of them
        if (first ? pv == b : pv == a) put(v[b]), put(v[c]), put(v[a]);
        else if (first ? pv == c : pv == b) put(v[c]), put(v[a]), put(v[b]);
        else put(v[a]), put(v[b]), put(v[c]);
    };
    switch (p) {
    case Q::kPoints: for (uint32_t i = 0; i < n; ++i) put(v[i]); break;
    case Q::kLines: for (uint32_t i = 0; i + 1 < n; i += 2) put(v[i]), put(v[i + 1]); break;
    case Q::kLineStrip: case Q::kLineLoop:
        if (n < 2) break;
        for (uint32_t i = 0; i < n; ++i) put(v[i]);
        if (p == Q::kLineLoop) put(v[0]);
        put(~0u);
        break;
    case Q::kTriangles: for (uint32_t i = 0; i + 2 < n; i += 3) tri(i, i + 1, i + 2, first ? i : i + 2); break;
    case Q::kTriangleStrip:
        for (uint32_t i = 0; i + 2 < n; ++i) {
            if (i & 1) tri(i + 1, i, i + 2, first ? i : i + 2);
            else tri(i, i + 1, i + 2, first ? i : i + 2);
        }
        break;
    case Q::kTriangleFan: for (uint32_t i = 1; i + 1 < n; ++i) tri(0, i, i + 1, first ? i : i + 1); break;
    case Q::kPolygon: for (uint32_t i = 1; i + 1 < n; ++i) tri(0, i, i + 1, 0); break;
    case Q::kQuads:
        for (uint32_t i = 0; i + 3 < n; i += 4) {
            if (first) tri(i, i + 1, i + 2, i), tri(i, i + 2, i + 3, i);
            else tri(i, i + 1, i + 3, i + 3), tri(i + 1, i + 2, i + 3, i + 3);
        }
        break;
    case Q::kQuadStrip:
        for (uint32_t i = 0; i + 3 < n; i += 2) tri(i, i + 1, i + 3, first ? i : i + 3), tri(i + 2, i, i + 3, first ? i : i + 3);
        break;
    default: break;
    }
}

// Triangles of the driver's GS in polygon mode line or point, in the order of the software pipe (put() in
// sw_pipe_geom.cc, which keeps the provoking vertex first or last) with their boundary edges, bit k from vertex k:
// diagonals of split primitives are none, edge flags (flag(i) of v[i]) apply to triangles, quads and polygons.
// put(a, b, c, edges, GL primitive of the run)
template <class Flag, class Out> void outline(abi::PipePrim p, bool first, const uint32_t* v, uint32_t n, Flag&& flag, Out&& put) {
    using Q = abi::PipePrim;
    auto e = [&](uint32_t a, uint32_t b, uint32_t c, uint32_t m) { return m & (flag(a) | flag(b) << 1 | flag(c) << 2); };
    switch (p) {
    case Q::kTriangles: for (uint32_t i = 0; i + 2 < n; i += 3) put(v[i], v[i + 1], v[i + 2], e(i, i + 1, i + 2, 7), i / 3); break;
    case Q::kTriangleStrip:
        for (uint32_t i = 0; i + 2 < n; ++i) {
            if (!(i & 1)) put(v[i], v[i + 1], v[i + 2], 7u, i);
            else if (first) put(v[i], v[i + 2], v[i + 1], 7u, i);
            else put(v[i + 1], v[i], v[i + 2], 7u, i);
        }
        break;
    case Q::kTriangleFan:
        for (uint32_t i = 1; i + 1 < n; ++i) {
            if (first) put(v[i], v[i + 1], v[0], 7u, i - 1);
            else put(v[0], v[i], v[i + 1], 7u, i - 1);
        }
        break;
    case Q::kQuads:
        for (uint32_t i = 0; i + 3 < n; i += 4) {
            if (first) put(v[i], v[i + 1], v[i + 2], e(i, i + 1, i + 2, 3), i / 4), put(v[i], v[i + 2], v[i + 3], e(i, i + 2, i + 3, 6), i / 4);
            else put(v[i], v[i + 1], v[i + 3], e(i, i + 1, i + 3, 5), i / 4), put(v[i + 1], v[i + 2], v[i + 3], e(i + 1, i + 2, i + 3, 3), i / 4);
        }
        break;
    case Q::kQuadStrip:
        for (uint32_t i = 0; i + 3 < n; i += 2) {
            put(v[i], v[i + 1], v[i + 3], 3u, i / 2);
            if (first) put(v[i], v[i + 3], v[i + 2], 6u, i / 2);
            else put(v[i + 2], v[i], v[i + 3], 5u, i / 2);
        }
        break;
    case Q::kPolygon:
        for (uint32_t i = 1; i + 1 < n; ++i) put(v[0], v[i], v[i + 1], e(0, i, i + 1, (i == 1 ? 1u : 0u) | 2u | (i + 2 == n ? 4u : 0u)), 0u);
        break;
    default: break;
    }
}

// GL primitives of a run of n vertices
uint32_t gl_prims(abi::PipePrim p, uint32_t n) {
    using Q = abi::PipePrim;
    switch (p) {
    case Q::kTriangles: return n / 3;
    case Q::kTriangleStrip: case Q::kTriangleFan: return n > 2 ? n - 2 : 0;
    case Q::kQuads: return n / 4;
    case Q::kQuadStrip: return n >= 4 ? (n - 2) / 2 : 0;
    case Q::kPolygon: return n > 2 ? 1 : 0;
    default: return 0;
    }
}

uint32_t expanded(abi::PipePrim p, uint32_t n) {
    using Q = abi::PipePrim;
    switch (p) {
    case Q::kLineLoop: return n > 1 ? n + 2 : 0;
    case Q::kLineStrip: return n > 1 ? n + 1 : 0;
    case Q::kTriangleStrip: case Q::kTriangleFan: case Q::kPolygon: return n > 2 ? 3 * (n - 2) : 0;
    case Q::kQuads: return n / 4 * 6;
    case Q::kQuadStrip: return n >= 4 ? (n - 2) / 2 * 6 : 0;
    default: return n;
    }
}

// --- draws ---

struct Bound {
    Res* res[64];
    uint32_t n = 0;
    Res* wrote[9 + abi::kPipeMaxStreamBuffers]; // targets and stream output
    uint32_t nw = 0;
    bool add(Res* r) {
        if (!r || n >= 64) return false;
        res[n++] = r;
        return true;
    }
};

uint32_t vertex_fmt(PipeFmt f) {
    const P::FmtInfo& fi = P::fmt_info(f);
    if (fi.kind == P::kUscaled || fi.kind == P::kSscaled || fi.compressed) return 0;
    return svga_fmt(f);
}

bool set_cb(SvgaDev& d, uint32_t slot, uint32_t type, uint32_t sid, uint32_t off, uint32_t bytes) {
    px(d).cb_sid[type - kShaderVs][slot] = sid;
    return put3d(d, true, kCmdDxSetSingleConstantBuffer, slot, type, sid, off, bytes);
}

bool upload_consts(SvgaDev& d, const P::State& st, uint32_t stage, const S::Module& ir, uint32_t type, const uint32_t* drv,
                   Bound& b) {
    Px& p = px(d);
    uint32_t off;
    uint8_t* c = ring_alloc(d, kSm4DriverVec4s * 16u, off);
    if (!c) return false;
    __builtin_memcpy(c, drv, kSm4DriverVec4s * 16u);
    if (!ring_push(d, p.ring_cb, off, kSm4DriverVec4s * 16u) ||
        !set_cb(d, kSm4DriverCb, type, p.ring_cb->sid, off, kSm4DriverVec4s * 16u))
        return false;
    for (const S::ConstBuf& cbd : ir.cbufs) {
        if (cbd.binding == kSm4DriverCb) continue; // the driver's GS
        const P::CBuf& cb = st.cb[stage][cbd.binding];
        const uint32_t bytes = cbd.vec4s * 16u;
        if (cb.cpu || !cb.mem.size || (cb.mem.vram & (kRingAlign - 1))) {
            // inline constants, or a buffer range at an offset the device may not bind: a copy in the ring
            const uint8_t* src = cb.cpu;
            SysBo* bo = nullptr;
            if (!src && cb.mem.size) {
                bo = bo_at(d, cb.mem.vram, cb.mem.size);
                if (!bo || !bo_cpu_read(d, *bo)) return false;
                src = bo->cpu + (cb.mem.vram - bo->off);
            }
            uint8_t* dst = ring_alloc(d, bytes, off);
            if (!dst) return false;
            const uint32_t have = cb.cpu ? cb.bytes : static_cast<uint32_t>(cb.mem.size);
            const uint32_t n = have < bytes ? have : bytes;
            if (src) __builtin_memcpy(dst, src, n);
            __builtin_memset(dst + n, 0, bytes - n);
            if (!ring_push(d, p.ring_cb, off, bytes) ||
                !set_cb(d, cbd.binding, type, p.ring_cb->sid, off, bytes))
                return false;
            continue;
        }
        uint32_t o;
        Res* r = buffer_res(d, cb.mem, kSurfBindConstantBuffer, o);
        if (!r || !b.add(r)) return false;
        const uint32_t n = cb.mem.size < bytes ? static_cast<uint32_t>(cb.mem.size + 15) & ~15u : bytes;
        if (!set_cb(d, cbd.binding, type, r->sid, o, n)) return false;
    }
    return true;
}

bool bind_textures(SvgaDev& d, const P::State& st, uint32_t stage, const S::Module& ir, uint32_t type, Sm4Key& key,
                   Bound& b) {
    uint32_t views[kSm4Units], samps[kSm4Units], n = 0;
    for (uint32_t u = 0; u < kSm4Units; ++u) views[u] = samps[u] = kInvalidId;
    for (const S::Sampler& sm : ir.samplers) {
        const P::TexBinding& tb = st.tex[stage][sm.unit];
        if (!tb.bound()) continue;
        Res* r;
        uint32_t elem = 0;
        if (tb.tex.target == abi::PipeTexTarget::kBuffer) {
            const uint32_t es = P::fmt_info(tb.tex.fmt).bytes;
            r = buffer_res(d, tb.tex.mem, kBufFlags, elem);
            if (elem % es) return false; // views start at an element (GL 4.3's TEXTURE_BUFFER_OFFSET_ALIGNMENT is 16)
            elem /= es;
        } else r = tex_res(d, tb.tex);
        if (!r || !b.add(r)) return false;
        // D3D10 filters cube maps across their faces only: GL's without seamless filtering sample a face (sm4.cc)
        const bool faces = tb.samp.cube_faces && (tb.tex.target == abi::PipeTexTarget::kCube ||
                                                  tb.tex.target == abi::PipeTexTarget::kCubeArray);
        if (faces) key.cube_faces = static_cast<uint16_t>(key.cube_faces | 1u << sm.unit);
        views[sm.unit] = srv(d, *r, tb.tex, elem, faces);
        if (sm.target != S::TexTarget::kBuffer && !S::is_ms(sm.target)) samps[sm.unit] = sampler(d, tb.samp);
        if (views[sm.unit] == kInvalidId) return false;
        for (uint32_t c = 0; c < 4; ++c) key.swz[sm.unit][c] = tb.tex.swizzle[c];
        if (sm.unit + 1u > n) n = sm.unit + 1u;
    }
    if (!n) return true;
    uint32_t body[2 + kSm4Units];
    body[0] = 0, body[1] = type;
    __builtin_memcpy(body + 2, views, n * 4u);
    if (!put3dv(d, true, kCmdDxSetShaderResources, body, 2 + n)) return false; // D:520-528, the ids follow
    __builtin_memcpy(body + 2, samps, n * 4u);
    __builtin_memcpy(px(d).bound_samp[type - kShaderVs], samps, n * 4u);
    return put3dv(d, true, kCmdDxSetSamplers, body, 2 + n);
}

void expand_free(SvgaDev& d, Expand* e) {
    for (Variant* v : e->sh.vars) variant_free(d, v);
    usr::destroy(e);
}

// A shader of the driver (expand.h) after the outputs of a VS variant, or none, made once per key
Expand* expand_get(SvgaDev& d, const ExpandKey& k, const Variant* vv) {
    Px& p = px(d);
    for (Expand* e : p.expands)
        if (e->key.same(k)) return p.vlru.touch(e->sh.vars[0], p.stamp), e;
    variant_evict(d);
    Expand* e = usr::make<Expand>();
    if (!e || !p.expands.reserve(p.expands.size() + 1) || !e->key.copy(k) || expand_gs(k, e->sh.ir)) return usr::destroy(e), nullptr;
    Sm4Key gk;
    sm4_key_init(gk);
    gk.sm41 = p.sm41, gk.raw_pos = true;
    if ((vv && !gk.link.append(vv->outputs.data(), vv->outputs.size())) || !variant(d, e->sh, gk, e)) return expand_free(d, e), nullptr;
    (void)p.expands.push(e);
    return e;
}

// The driver's GS between a VS variant and the FS; kExpandLineCount without the FS
Expand* expand_variant(SvgaDev& d, const P::State& st, abi::PipePrim prim, uint8_t kind, bool stipple, bool aa, bool strip,
                        const S::Module& vs, const Variant& vv, const S::Module& fs) {
    const P::Raster& r = st.rs;
    ExpandKey k;
    const bool counting = kind == kExpandLineCount;
    k.kind = kind, k.stipple = stipple, k.aa = aa, k.strip = strip && !counting, k.first = provoking_first(r, prim);
    k.offset = (kind == kExpandTriLines && (r.flags & abi::kPipeRsOffsetLine)) ||
               (kind == kExpandTriPoints && (r.flags & abi::kPipeRsOffsetPoint));
    k.sprite_lower = r.flags & abi::kPipeRsPointSpriteLowerLeft;
    k.grid = (kind == kExpandPoints || kind == kExpandTriPoints) && !aa && !(r.flags & abi::kPipeRsPointSprite);
    k.win_lower = k.grid && (r.flags & abi::kPipeRsWindowLowerLeft);
    if (vv.outputs.size() > 64 || vv.outputs.size() != vs.outputs.size() || !k.vin.reserve(vv.outputs.size())) return nullptr;
    for (uint32_t i = 0; i < vv.outputs.size(); ++i) {
        (void)k.vin.push(ExpandIn{vv.outputs[i].sem, vv.outputs[i].index, vs.outputs[i].mask});
        k.prog_size |= vv.outputs[i].sem == S::Sem::kPointSize && (r.flags & abi::kPipeRsProgPointSize);
    }
    if (counting) k.first = k.stipple = false, k.sprite_lower = false;
    for (uint32_t n = 0; n < (counting ? 0u : fs.inputs.size()); ++n) {
        const S::Io& io = fs.inputs[n];
        k.sprite |= io.sem == S::Sem::kPointCoord, k.prim_id |= io.sem == S::Sem::kPrimitiveId;
        const bool flat = io.interp == S::Interp::kFlat || ((r.flags & abi::kPipeRsFlatShade) && io.sem == S::Sem::kColor);
        for (uint32_t i = 0; i < k.vin.size(); ++i)
            if (k.vin[i].sem == io.sem && k.vin[i].index == io.index) {
                if (flat) k.flat |= uint64_t{1} << i;
                else if (io.interp == S::Interp::kNoPerspective) k.nopersp |= uint64_t{1} << i;
            }
    }
    return expand_get(d, k, &vv);
}

// Depth-stencil and rasterizer state of a draw (cull GL's) or of its pass of one face (cull the other face); the
// driver's GS culls triangles itself and keeps their facing, its points and lines face front
bool face_state(SvgaDev& d, const P::State& st, abi::PipePrim prim, uint8_t xk, abi::PipeCull cull) {
    const P::DepthStencil& z = st.ds;
    const bool tri = tri_prim(prim);
    const P::Stencil& fr = tri && cull == abi::PipeCull::kFront ? z.back : z.front;
    const bool one = xk == kExpandPoints || xk == kExpandLines || !tri || cull != abi::PipeCull::kNone;
    const P::Stencil& bk = one ? fr : z.back;
    const uint32_t dss = ds_state(d, st, fr, bk), rs = rs_state(d, st, prim, xk != kExpandNone, cull);
    const uint32_t ref = fr.ref;
    return dss != kInvalidId && rs != kInvalidId && bind_obj(d, kCoDepthStencil, dss, &ref, 1) &&
           bind_obj(d, kCoRasterizerState, rs);
}

// D3D10 has one stencil reference and mask and one fill mode for both faces: GL's that differ per face draw the front
// faces, then the back faces (the order of overlapping front and back fragments changes, the vertices run twice)
bool words_view(SvgaDev& d) {
    Px& p = px(d);
    if (p.words_view == kInvalidId) {
        const uint32_t w[] = {p.ring_vb->sid, svga_fmt(PipeFmt::kR32Uint), kResBuffer, 0u, kRingBytes / 4u, 0u, 0u};
        p.words_view = obj_get(d, kCoSrView, w, 7, p.ring_vb->sid);
    }
    return p.words_view != kInvalidId;
}

bool face_passes(const P::State& st, abi::PipePrim prim) {
    const P::DepthStencil& z = st.ds;
    if (!tri_prim(prim) || st.rs.cull != abi::PipeCull::kNone) return false;
    const bool stencil = z.stencil && st.zs.valid() && P::fmt_has_stencil(st.zs.fmt);
    return st.rs.poly_front != st.rs.poly_back ||
           (stencil && (z.front.ref != z.back.ref || z.front.mask != z.back.mask || z.front.writemask != z.back.writemask));
}

// The passes of a stippled strip (expand.h): counting, or the draw with the scan's view; segments per instance
struct StripPass {
    bool counting = false;
    uint32_t view = kInvalidId, segs = 0;
};

// Everything but the draw command itself for the faces a pass draws (cull, their polygon mode); xk the expansion
// (expansion()), words the first ring element of its triangle or strip words, which the FS reads with fs_words. False
// before anything the device would draw
bool so_state(SvgaDev& d, const P::State& st, const Variant& vv, Bound& b);

bool so_bind(SvgaDev& d, const P::StreamOut& so, Bound* b);

// No stream output: the targets go before the definition (D3D unbinds them alike)
bool so_off(SvgaDev& d) {
    Px& p = px(d);
    const uint32_t body[1] = {0u};
    p.so_on = false;
    return put3dv(d, true, kCmdDxSetSoTargets, body, 1) &&
           (p.bound[kCoStreamOutput] == kInvalidId || bind_obj(d, kCoStreamOutput, kInvalidId));
}

bool draw_state(SvgaDev& d, P::State& st, abi::PipePrim prim, uint32_t vid_bias, Bound& b, abi::PipeCull cull,
                abi::PipePolyMode mode, uint8_t xk, uint32_t words, bool fs_words, const StripPass* sp = nullptr,
                bool inst = false, bool capture = false) {
    Px& p = px(d);
    Shader* vs = reinterpret_cast<Shader*>(st.vs);
    Shader* fs = reinterpret_cast<Shader*>(st.fs);
    Shader* gs = reinterpret_cast<Shader*>(st.gs); // the GL program's, never with the driver's
    if (!vs || !fs || st.tcs || st.ff || st.views > 1 || (gs && (xk || sp))) return false;
    if (inst && !(vs = inst_vs(*vs))) return false;
    const bool counting = sp && sp->counting;

    // Targets; none while counting. Layered ones of one layer count (D3D10's views of a draw)
    uint32_t rt[8], nrt = 0, level, layer, layers = 0;
    auto layered = [&](const P::Surface& s) {
        const uint32_t n = s.layers ? s.layers : 1u;
        if (layers && n != layers) return false;
        return layers = n, true;
    };
    for (uint32_t i = 0; i < st.ncolor && i < 8 && !counting; ++i) {
        rt[i] = kInvalidId;
        if (!st.color[i].valid()) continue;
        if (!layered(st.color[i])) return false;
        Res* r = target_res(d, st.color[i], level, layer);
        if (!r || !b.add(r) || b.nw >= 9) return false;
        b.wrote[b.nw++] = r;
        rt[i] = rtv(d, *r, level, layer, layers);
        if (rt[i] == kInvalidId) return false;
        nrt = i + 1;
    }
    uint32_t ds = kInvalidId;
    if (st.zs.valid() && !counting) {
        if (st.stencil.valid() && st.stencil.mem.vram != st.zs.mem.vram) return false;
        if (!layered(st.zs)) return false;
        Res* r = target_res(d, st.zs, level, layer);
        if (!r || !b.add(r)) return false;
        b.wrote[b.nw++] = r;
        ds = dsv(d, *r, level, layer, layers);
        if (ds == kInvalidId) return false;
    }

    // Shaders: the FS variant links to the outputs of the stage before it, the driver's GS where it expands primitives
    const P::Raster& r = st.rs;
    const bool tri = tri_prim(prim), pl = xk == kExpandPoints || xk == kExpandLines;
    Sm4Key vkey, fkey, gkey;
    sm4_key_init(vkey), sm4_key_init(fkey), sm4_key_init(gkey);
    vkey.sm41 = fkey.sm41 = gkey.sm41 = p.sm41, vkey.raw_pos = xk != kExpandNone || gs;
    gkey.no_layer = layers < 2;
    for (uint32_t i = 0; capture && i < st.so.ndecl; ++i) {
        const S::Sem sem = st.so.decl[i].sem;
        (gs ? gkey : vkey).so_raw |= sem == S::Sem::kPosition || sem == S::Sem::kClipDist || sem == S::Sem::kCullDist ||
                                     sem == S::Sem::kPointSize;
    }
    fkey.two_side = !pl && (r.flags & abi::kPipeRsTwoSide), fkey.flat_color = r.flags & abi::kPipeRsFlatShade;
    fkey.all_front = pl;
    const bool gl = xk == kExpandLines || xk == kExpandTriLines, gp = xk == kExpandPoints || xk == kExpandTriPoints;
    const bool stipple = gl && (r.flags & abi::kPipeRsLineStipple);
    const uint32_t ns = P::target_samples(st);
    // Sample shading only with multisample rasterization (GL 4.6 section 14.3.1.1); without it D3D would still run an FS
    // with SV_SampleIndex or sample inputs per sample, GL gives sample 0 at the pixel centre
    const bool msr = ns > 1 && (r.flags & abi::kPipeRsMultisample);
    fkey.per_sample = msr && st.ms.per_sample(ns), fkey.center = ns > 1 && !msr;
    if (gl && (r.flags & abi::kPipeRsLineSmooth)) fkey.aa = stipple ? 5 : 1;
    else if (gp && (r.flags & abi::kPipeRsPointSmooth)) fkey.aa = 2;
    fkey.line_stipple = stipple && !fkey.aa;
    fkey.poly_stipple = tri && (r.flags & abi::kPipeRsPolyStipple) && mode == abi::PipePolyMode::kFill;
    fkey.prim_words = fs_words;
    if (!bind_textures(d, st, 0, vs->ir, kShaderVs, vkey, b) ||
        (gs && !bind_textures(d, st, P::kStageGs, gs->ir, kShaderGs, gkey, b)) ||
        (!counting && !bind_textures(d, st, P::kStageFs, fs->ir, kShaderPs, fkey, b)))
        return false;
    Variant* vv = variant(d, *vs, vkey);
    Variant* uv = nullptr; // the GL program's GS
    if (vv && gs && gkey.link.append(vv->outputs.data(), vv->outputs.size())) uv = variant(d, *gs, gkey);
    if (gs && !uv) return false;
    Expand* ge = vv && xk ? expand_variant(d, st, prim, counting ? uint8_t{kExpandLineCount} : xk, stipple, fkey.aa != 0, sp != nullptr,
                                           vs->ir, *vv, fs->ir)
                          : nullptr;
    Variant* gv = ge ? ge->sh.vars[0] : uv;
    const Variant* last = gv ? gv : vv;
    if (!vv || (xk && !gv) || !fkey.link.append(last->outputs.data(), last->outputs.size())) return false;
    Variant* fv = counting ? nullptr : variant(d, *fs, fkey);
    if (!fv && !counting) return false;

    // Constants: the driver's, then the IR's
    const P::Viewport& vp = st.vp;
    const bool up = vp.h < 0, half_z = r.flags & abi::kPipeRsClipHalfZ;
    uint32_t tw = 0, th = 0;
    for (uint32_t i = 0; i < st.ncolor && i < 8; ++i)
        if (st.color[i].valid()) tw = st.color[i].width, th = st.color[i].height;
    if (!th && st.zs.valid()) tw = st.zs.width, th = st.zs.height;
    uint32_t drv[kSm4DriverVec4s * 4] = {};
    drv[0] = fb32(1.0f), drv[1] = fb32(up ? 1.0f : -1.0f), drv[2] = fb32(half_z ? 1.0f : 0.5f), drv[3] = vid_bias;
    drv[4 * kSm4RowBias + 2] = fb32(half_z ? 0.0f : 0.5f);
    for (uint32_t k = 0; k < 8; ++k) drv[4 * kSm4RowClip + k] = r.clip_mask >> k & 1 ? ~0u : 0u;
    if (!upload_consts(d, st, 0, vs->ir, kShaderVs, drv, b)) return false;
    if (uv && !upload_consts(d, st, P::kStageGs, gs->ir, kShaderGs, drv, b)) return false;
    // The driver's GS: D3D's depth range (expand.h)
    namespace fm = gpu::fmath;
    const float zn = fm::clamp(vp.znear, 0.0f, 1.0f), zf = fm::clamp(vp.zfar, 0.0f, 1.0f);
    const bool zclamp = r.flags & abi::kPipeRsDepthClamp;
    const float zlo = zclamp ? fm::min(zn, zf) : 0.0f, zhi = zclamp ? fm::max(zn, zf) : 1.0f;
    if (ge) {
        // The GL viewport in rows of the target, its size, its depth in D3D's range, polygon offset and facing
        float* g = reinterpret_cast<float*>(drv + 4 * kSm4RowGs);
        g[0] = vp.x + vp.w * 0.5f, g[1] = vp.y + vp.h * 0.5f, g[2] = vp.w * 0.5f, g[3] = vp.h * 0.5f;
        const float pw = r.point_size < 1.0f ? 1.0f : r.point_size > 4096.0f ? 4096.0f : r.point_size;
        const float lw = fm::round_even(r.line_width), lw1 = lw < 1.0f ? 1.0f : lw > 4096.0f ? 4096.0f : lw;
        g[4] = 2.0f / static_cast<float>(tw), g[5] = -2.0f / static_cast<float>(th);
        const float aw = r.line_width < 1.0f ? 1.0f : r.line_width > 4096.0f ? 4096.0f : r.line_width; // unrounded
        g[6] = xk == kExpandPoints || xk == kExpandTriPoints ? pw : (r.flags & abi::kPipeRsLineSmooth ? aw : lw1) * 0.5f;
        g[7] = 1.0f / 256.0f;
        const float sz = half_z ? zf - zn : (zf - zn) * 0.5f, cz = half_z ? zn : zn + sz;
        g[8] = sz, g[9] = cz - zlo, g[10] = half_z ? 0.0f : 1.0f, drv[4 * kSm4RowGs + 11] = zclamp ? ~0u : 0u;
        g[12] = zhi > zlo ? 1.0f / (zhi - zlo) : 0.0f, g[13] = r.offset_factor, g[14] = r.offset_units, g[15] = r.offset_clamp;
        // r of the offset as the software pipe takes it: 2 steps of fixed-point depth, 0 for float depth
        const PipeFmt zfmt = st.zs.valid() ? st.zs.fmt : PipeFmt::kNone;
        const bool zfloat = zfmt == PipeFmt::kZ32Float || zfmt == PipeFmt::kZ32FloatS8X24Uint;
        g[16] = zfmt == PipeFmt::kZ16Unorm ? 2.0f / 65536.0f : zfloat ? 0.0f : 2.0f / 16777216.0f;
        // front: the sign of the window area GL calls front (y down, negative counter-clockwise), and of det(x, y, w)
        const bool ccw = r.flags & abi::kPipeRsFrontCcw;
        g[23] = ccw ? -1.0f : 1.0f, g[17] = g[23] * (vp.h < 0 ? -1.0f : 1.0f) * (vp.w < 0 ? -1.0f : 1.0f);
        drv[4 * kSm4RowGs + 18] = cull == abi::PipeCull::kFront ? 1u : cull == abi::PipeCull::kBack ? 2u : 0u;
        drv[4 * kSm4RowGs + 19] = words;
        g[20] = vp.w != 0.0f ? fm::fabs(sz / g[2]) : 0.0f, g[21] = vp.h != 0.0f ? fm::fabs(sz / g[3]) : 0.0f, g[22] = cz;
        drv[4 * kSm4RowGs + 24] = sp ? sp->segs : 0u;
        if (!upload_consts(d, st, P::kStageGs, ge->sh.ir, kShaderGs, drv, b)) return false;
    }
    if (tri_expansion(xk) || fs_words) { // the triangle words: one view of the whole ring as uints
        if (!words_view(d)) return false;
        const uint32_t body[3] = {fs_words ? kSm4WordsUnit : 0u, fs_words ? kShaderPs : kShaderGs, p.words_view};
        if (p.words_view == kInvalidId || !put3dv(d, true, kCmdDxSetShaderResources, body, 3)) return false;
    }
    if (sp && !counting) { // strip words and the scan
        if (!words_view(d)) return false;
        const uint32_t body[4] = {0u, kShaderGs, p.words_view, sp->view};
        if (!put3dv(d, true, kCmdDxSetShaderResources, body, 4)) return false;
    }
    // FS: FragCoord.y = row * x + y of SV_Position.y, the row's centre; stipple rows and the line pattern
    const P::CoordRows cr = P::coord_rows(r.flags, r.coord_row, th);
    uint32_t* fdrv = p.fdrv;
    __builtin_memset(fdrv, 0, sizeof(p.fdrv));
    fdrv[0] = fb32(cr.scale), fdrv[1] = fb32(cr.offset);
    const bool lower = r.flags & abi::kPipeRsFragCoordLowerLeft;
    fdrv[2] = lower ? ~0u : 1u, fdrv[3] = lower ? th - 1u : 0u;
    fdrv[4] = r.line_pattern, fdrv[5] = r.line_factor ? r.line_factor : 1u, fdrv[6] = words;
    for (uint32_t k = 0; k < 32; ++k) fdrv[4 * (kSm4RowStipple + k)] = r.poly_stipple[k];
    if (!counting && !upload_consts(d, st, P::kStageFs, fs->ir, kShaderPs, fdrv, b)) return false;

    // Vertex input: one element per VS input register, unbound locations from a constant buffer of the ring
    gpu::Vec<uint32_t> el, cvals;
    uint32_t vbs[3 * (P::kMaxVertexBuffers + 1)] = {};
    uint32_t nel = 0, nvb = 0, ncv = 0;
    if (!el.resize(6 * vs->ir.inputs.size()) || !cvals.resize(4 * vs->ir.inputs.size())) return false;
    for (uint32_t i = 0; i < vs->ir.inputs.size(); ++i) {
        const S::Io& io = vs->ir.inputs[i];
        if (io.sem != S::Sem::kGeneric) continue;
        const P::Attrib* a = nullptr;
        for (uint32_t k = 0; k < st.nattrib; ++k)
            if (st.attrib[k].location == io.index) a = &st.attrib[k];
        uint32_t* e = el.data() + 6 * nel++;
        if (a && a->slot < P::kMaxVertexBuffers && st.vb[a->slot].mem.size) {
            const P::VertexBuffer& vb = st.vb[a->slot];
            const uint32_t f = vertex_fmt(a->fmt);
            if (!f) return false;
            e[0] = a->slot, e[1] = a->offset, e[2] = f, e[3] = vb.divisor ? 1u : 0u, e[4] = vb.divisor, e[5] = i;
            if (a->slot + 1u > nvb) nvb = a->slot + 1u;
        } else {
            __builtin_memcpy(cvals.data() + 4 * ncv, st.attrib_value[io.index < P::kMaxAttribs ? io.index : 0], 16);
            e[0] = kConstSlot, e[1] = 16 * ncv++, e[2] = 47, e[3] = 1, e[4] = 0, e[5] = i; // R32G32B32A32_UINT, per instance
        }
    }
    for (uint32_t s = 0; s < nvb; ++s) {
        uint32_t o = 0;
        Res* r = st.vb[s].mem.size ? buffer_res(d, st.vb[s].mem, kBufFlags, o) : nullptr;
        if (st.vb[s].mem.size && (!r || !b.add(r))) return false;
        vbs[3 * s] = r ? r->sid : kInvalidId, vbs[3 * s + 1] = st.vb[s].stride, vbs[3 * s + 2] = o;
    }
    if (ncv) {
        uint32_t off;
        uint8_t* c = ring_alloc(d, ncv * 16u, off);
        if (!c) return false;
        __builtin_memcpy(c, cvals.data(), ncv * 16u);
        if (!ring_push(d, p.ring_vb, off, ncv * 16u)) return false;
        for (uint32_t s = nvb; s < kConstSlot; ++s) vbs[3 * s] = kInvalidId;
        vbs[3 * kConstSlot] = p.ring_vb->sid, vbs[3 * kConstSlot + 1] = 0, vbs[3 * kConstSlot + 2] = off;
        nvb = kConstSlot + 1;
    }
    const uint32_t layout = nel ? obj_get(d, kCoElementLayout, el.data(), 6 * nel) : kInvalidId;
    if (nel && layout == kInvalidId) return false;
    uint32_t vbody[1 + 3 * (P::kMaxVertexBuffers + 1)];
    vbody[0] = 0;
    __builtin_memcpy(vbody + 1, vbs, nvb * 12u);
    for (uint32_t s = 0; s < nvb; ++s) p.vb_sid[s] = vbs[3 * s];
    if (!bind_obj(d, kCoElementLayout, layout) || (nvb && !put3dv(d, true, kCmdDxSetVertexBuffers, vbody, 1 + 3 * nvb)))
        return false;

    // Fixed-function state
    const uint32_t bs = blend_state(d, st);
    const uint32_t brest[5] = {fb32(st.blend_color[0]), fb32(st.blend_color[1]), fb32(st.blend_color[2]),
                               fb32(st.blend_color[3]), st.ms.mask};
    if (bs == kInvalidId || !bind_obj(d, kCoBlendState, bs, brest, 5)) return false;
    if (!face_state(d, st, prim, xk, cull)) return false;
    // D:553-570 viewport and scissor; GL's upward viewports become D3D's with the VS flipping y, the driver's GS places
    // its triangles in a viewport of the whole target
    const float top = up ? vp.y + vp.h : vp.y, h = up ? -vp.h : vp.h;
    const bool vok = ge ? put3d(d, true, kCmdDxSetViewports, 0u, fb32(0.0f), fb32(0.0f), fb32(static_cast<float>(tw)),
                                fb32(static_cast<float>(th)), fb32(zlo), fb32(zhi))
                        : put3d(d, true, kCmdDxSetViewports, 0u, fb32(vp.x), fb32(top), fb32(vp.w), fb32(h), fb32(vp.znear),
                                fb32(vp.zfar));
    if (!vok) return false;
    const P::Rect& sc = st.scissor;
    if (st.scissor_en && !put3d(d, true, kCmdDxSetScissorRects, 0u, sc.x, sc.y, sc.x + sc.w, sc.y + sc.h)) return false;

    uint32_t tb[1 + 8];
    tb[0] = ds;
    __builtin_memcpy(tb + 1, rt, nrt * 4u);
    const uint32_t gid = gv ? gv->shid : kInvalidId;
    if (gid != p.bound_sh[2] && !bind_shader(d, kShaderGs, gid)) return false;
    if (capture && st.so.nbuf ? !so_state(d, st, uv ? *uv : *vv, b) : p.so_on && !so_off(d)) return false;
    return put3dv(d, true, kCmdDxSetRenderTargets, tb, 1 + nrt) && bind_shader(d, kShaderVs, vv->shid) &&
           bind_shader(d, kShaderPs, fv ? fv->shid : kInvalidId);
}

// D:1466-1503 GL's stream output of the VS or GS: its registers by the variant's outputs, raw copies of position, clip
// distances and point size last (Sm4Key::so_raw); gaps by entries without a register (SM5, as Mesa's
// svga_pipe_streamout.c:181-201). D:521-533 targets at the ranges' starts, or appended where the last draw ended
bool so_state(SvgaDev& d, const P::State& st, const Variant& vv, Bound& b) {
    Px& p = px(d);
    const P::StreamOut& so = st.so;
    gpu::Vec<uint32_t> w;
    if (!w.resize(2 + 64 * 4 + 4)) return false;
    for (uint32_t& v : w) v = 0;
    uint32_t n = 0, at[abi::kPipeMaxStreamBuffers] = {};
    auto entry = [&](uint32_t slot, uint32_t reg, uint32_t mask) {
        if (n >= 64) return false;
        uint32_t* e = w.data() + 1 + 4 * n++;
        e[0] = slot, e[1] = reg, e[2] = mask;
        return true;
    };
    for (uint32_t i = 0; i < so.ndecl; ++i) {
        const P::StreamDecl& c = so.decl[i];
        const bool raw = c.sem == S::Sem::kPosition || c.sem == S::Sem::kClipDist || c.sem == S::Sem::kCullDist ||
                         c.sem == S::Sem::kPointSize;
        uint32_t reg = kInvalidId;
        for (uint32_t r = 0; r < vv.outputs.size(); ++r)
            if (vv.outputs[r].sem == c.sem && vv.outputs[r].index == c.index && (reg == kInvalidId || raw)) reg = r;
        if (reg == kInvalidId || c.buffer >= abi::kPipeMaxStreamBuffers) return false;
        for (uint32_t gap = c.offset / 4u - at[c.buffer]; gap;) {
            const uint32_t k = gap > 4 ? 4 : gap;
            if (!p.sm5 || !entry(c.buffer, kInvalidId, (1u << k) - 1u)) return false;
            gap -= k, at[c.buffer] += k;
        }
        if (!entry(c.buffer, reg, ((1u << c.count) - 1u) << c.first)) return false;
        at[c.buffer] += c.count;
    }
    w[0] = n;
    for (uint32_t k = 0; k < so.nbuf; ++k) w[1 + 64 * 4 + k] = so.buf[k].stride;
    const uint32_t id = obj_get(d, kCoStreamOutput, w.data(), static_cast<uint32_t>(w.size()));
    if (id == kInvalidId || (p.bound[kCoStreamOutput] != id && !bind_obj(d, kCoStreamOutput, id))) return false;
    return so_bind(d, so, &b);
}

bool so_bind(SvgaDev& d, const P::StreamOut& so, Bound* b) {
    uint32_t t[1 + 3 * abi::kPipeMaxStreamBuffers] = {};
    for (uint32_t k = 0; k < so.nbuf; ++k) {
        uint32_t off = 0;
        Res* r = buffer_res(d, so.buf[k].mem, kBufFlags, off);
        if (!r || (b && !b->add(r))) return false;
        if (b) b->wrote[b->nw++] = r;
        t[1 + 3 * k] = r->sid, t[2 + 3 * k] = so.append ? ~0u : off, t[3 + 3 * k] = static_cast<uint32_t>(so.buf[k].mem.size);
    }
    px(d).so_on = true;
    return put3dv(d, true, kCmdDxSetSoTargets, t, 1 + 3 * so.nbuf);
}

// Every surface the draw reads is current on the device, the targets hold the device's newest copy after it
bool use_all(SvgaDev& d, Bound& b) {
    for (uint32_t i = 0; i < b.n; ++i)
        if (!res_use(d, *b.res[i])) return false;
    return true;
}

// Scalars of the outputs of the driver's GS for triangles: twelve vertices within SM4's 1024
bool tri_gs_fits(const P::State& st) {
    uint32_t n = 4 + 8 + 4 + 1; // position, antialiasing frame or stipple start, sprite coordinate, primitive id
    for (const S::Io& io : reinterpret_cast<Shader*>(st.vs)->ir.outputs)
        if (io.sem != S::Sem::kPosition && io.sem != S::Sem::kPointSize) n += static_cast<uint32_t>(__builtin_popcount(io.mask));
    return n * 12 <= 1024;
}

bool supported(const Px& p, const P::State& st, const P::Draw& dr) {
    const P::Raster& r = st.rs;
    if (!st.vs || !st.fs || st.tcs || st.ff || st.views > 1 || st.gfx_stores || st.so.ndecl > 64) return false;
    for (uint32_t i = 0; i < st.so.ndecl; ++i)
        if (st.so.decl[i].stream) return false;
    if (!topology(dr.prim).topo) return false;
    if (r.flags & abi::kPipeRsClampFragColor) return false;
    using M = abi::PipePolyMode;
    // A GL program's GS: GL's input primitive, no edge flags, strips the device rasterizes as GL does (expansion());
    // adjacent vertices only for it (D3D10 without a GS: UNVERIFIED)
    const Shader* gs = reinterpret_cast<const Shader*>(st.gs);
    const abi::PipePrim rp = raster_prim(st, dr.prim);
    if (gs) {
        const S::Module& fir = reinterpret_cast<const Shader*>(st.fs)->ir;
        if (split_prim(dr.prim) || st.edge.on || gs_input(dr.prim) != gs->ir.gs_in ||
            expansion(p, st, rp, r.poly_front, gs->ir, fir) || expansion(p, st, rp, r.poly_back, gs->ir, fir))
            return false;
        // Adjacent vertices as D3D10 takes them: no byte indices, restart only in strips at the all-ones index
        const P::IndexBuffer& ib = st.ib;
        const bool strip = dr.prim == abi::PipePrim::kLineStripAdj || dr.prim == abi::PipePrim::kTriangleStripAdj;
        const uint32_t full = ib.index_bytes == 2 ? 0xffffu : 0xffffffffu;
        if (adj_prim(dr.prim) && dr.indexed && (ib.index_bytes == 1 || (ib.restart && (!strip || ib.restart_index != full))))
            return false;
    } else if (adj_prim(dr.prim)) return false;
    const bool tri = tri_prim(rp);
    const bool tri_lines = tri && (r.poly_front == M::kLine || r.poly_back == M::kLine);
    if (tri && (tri_lines || r.poly_front == M::kPoint || r.poly_back == M::kPoint) && !tri_gs_fits(st)) return false;
    const P::DepthStencil& z = st.ds;
    if (z.bounds) return false;
    // Multisampling: targets of one sample count (D3D's), none without targets (forcedSampleCount is SM5), no alpha to
    // one (D3D has none, and the coverage needs the alpha first)
    const uint32_t n = P::target_samples(st);
    for (uint32_t i = 0; i < st.ncolor; ++i)
        if (st.color[i].valid() && st.color[i].samples != n) return false;
    if ((st.zs.valid() && st.zs.samples != n) || st.ms.alpha_to_one) return false;
    if (n > 1 && !st.zs.valid() && !st.ncolor) return false;
    // Multisample rasterization of round points (GL 2.1 section 3.3.3: circles over the samples, smooth or without
    // sprite rules) and of lines the driver's GS stipples (by pixels, not samples): declined. Smooth lines draw as others
    // there (draw())
    const bool msr = n > 1 && (r.flags & abi::kPipeRsMultisample);
    const bool points = rp == abi::PipePrim::kPoints || (tri && (r.poly_front == M::kPoint || r.poly_back == M::kPoint));
    const bool lines = line_prim(rp);
    if (msr && (((r.flags & (abi::kPipeRsPointSmooth | abi::kPipeRsPointSprite)) != abi::kPipeRsPointSprite && points) || ((r.flags & abi::kPipeRsLineStipple) && (tri_lines || (lines && !hw_lines(p, r))))))
        return false;
    if (dr.indexed && st.ib.index_bytes != 1 && st.ib.index_bytes != 2 && st.ib.index_bytes != 4) return false;
    return true;
}

bool draw_supported(FbDev* self, const P::State& st, const P::Draw& dr) {
    return dev(self).gb.px && supported(px(dev(self)), st, dr);
}

// Stream output buffers of at least bytes for the counts and scans of stippled strips, grown by doubling
bool scan_buffers(SvgaDev& d, uint64_t bytes) {
    Px& p = px(d);
    if (p.scan_bo[0] && p.scan_bo[0]->bytes >= bytes) return true;
    uint64_t n = p.scan_bo[0] ? p.scan_bo[0]->bytes : 64u << 10;
    while (n < bytes) n *= 2;
    if (n > 1u << 30) return false;
    for (uint32_t k = 0; k < 2; ++k) {
        if (p.scan_bo[k]) bo_give(d, p.scan_bo[k]);
        p.scan_res[k] = nullptr, p.scan_view[k] = kInvalidId;
        p.scan_bo[k] = bo_take(d, static_cast<uint32_t>(n));
        if (!p.scan_bo[k]) return false;
        p.scan_res[k] = res_get(d, *p.scan_bo[k], buffer_desc(static_cast<uint32_t>(n), kSurfBindStreamOutput | kSurfBindShaderResource));
        if (!p.scan_res[k]) return false;
        const uint32_t sid = p.scan_res[k]->sid;
        const uint32_t w[] = {sid, svga_fmt(PipeFmt::kR32Uint), kResBuffer, 0u, static_cast<uint32_t>(n / 4u), 0u, 0u};
        if ((p.scan_view[k] = obj_get(d, kCoSrView, w, 7, sid)) == kInvalidId) return false;
    }
    return true;
}

// D:1466-1503 a stream output of the x of one output register into buffer 0, four bytes per vertex
uint32_t so_define(SvgaDev& d, uint32_t reg) {
    uint32_t w[2 + 64 * 4 + 4] = {};
    w[0] = 1, w[2] = reg, w[3] = 0x1, w[1 + 64 * 4] = 4u;
    return obj_get(d, kCoStreamOutput, w, sizeof w / 4u);
}

bool so_targets(SvgaDev& d, const Res* r, uint32_t bytes) {
    const uint32_t body[4] = {0u, r ? r->sid : kInvalidId, 0u, r ? bytes : ~0u}; // D:521-533
    px(d).so_on = r != nullptr;
    return put3dv(d, true, kCmdDxSetSoTargets, body, 4);
}

// The stipple counters of the segments of stippled strips (expand.h): counted by stream output from the line list in
// the ring at ioff (2 segs indices), then scanned within their strips; last: the buffer with the inclusive sums
bool strip_scan(SvgaDev& d, P::State& st, const P::Draw& dr, uint32_t vid_bias, abi::PipeCull cull, abi::PipePolyMode mode,
                uint32_t words, uint32_t ioff, uint32_t segs, uint32_t longest, uint32_t& last) {
    Px& p = px(d);
    const uint32_t inst = dr.instances ? dr.instances : 1;
    const uint64_t bytes = uint64_t{segs} * inst * 4u;
    if (!scan_buffers(d, bytes)) return false;
    const bool aa = st.rs.flags & abi::kPipeRsLineSmooth;
    StripPass cp;
    cp.counting = true, cp.segs = segs;
    Bound b;
    if (!draw_state(d, st, dr.prim, vid_bias, b, cull, mode, kExpandLines, words, false, &cp)) return false;
    const uint32_t so_count = so_define(d, 0); // the counting GS has one output
    if (so_count == kInvalidId || !bind_obj(d, kCoStreamOutput, so_count) || !query_sync(d, 0) ||
        !so_targets(d, p.scan_res[0], static_cast<uint32_t>(bytes)) || !put3d(d, true, kCmdDxSetTopology, kPrimLineList) ||
        !put3d(d, true, kCmdDxSetIndexBuffer, p.ring_vb->sid, 77u, ioff) || !use_all(d, b))
        return false;
    p.ib_sid = p.ring_vb->sid;
    const uint32_t bv = static_cast<uint32_t>(dr.base_vertex);
    if (!(inst > 1 || dr.base_instance ? put3d(d, true, kCmdDxDrawIndexedInstanced, 2 * segs, inst, 0u, bv, dr.base_instance)
                                       : put3d(d, true, kCmdDxDrawIndexed, 2 * segs, 0u, bv)))
        return false;
    ++p.stamp;
    res_wrote(*p.scan_res[0]);
    ExpandKey sk;
    sk.kind = kExpandScan, sk.aa = aa;
    Expand* sv = expand_get(d, sk, nullptr);
    if (!sv) return false;
    const Variant& v = *sv->sh.vars[0];
    uint32_t reg = ~0u;
    for (uint32_t i = 0; i < v.outputs.size(); ++i)
        if (v.outputs[i].sem == kSm4CountVar.sem && v.outputs[i].index == kSm4CountVar.index) reg = i;
    const uint32_t so_scan = so_define(d, reg);
    if (so_scan == kInvalidId || !bind_obj(d, kCoStreamOutput, so_scan) ||
        !bind_shader(d, kShaderGs, kInvalidId) || !bind_shader(d, kShaderPs, kInvalidId) ||
        !bind_shader(d, kShaderVs, v.shid) || !bind_obj(d, kCoElementLayout, kInvalidId) ||
        !put3d(d, true, kCmdDxSetTopology, kPrimPointList) || !words_view(d))
        return false;
    uint32_t src = 0;
    for (uint64_t step = 1; step < longest; step *= kExpandScanRadix, src ^= 1) {
        uint32_t drv[kSm4DriverVec4s * 4] = {};
        drv[4 * kSm4RowGs + 19] = words, drv[4 * kSm4RowGs + 24] = segs, drv[4 * kSm4RowGs + 25] = static_cast<uint32_t>(step);
        Bound sb;
        const uint32_t views[4] = {0u, kShaderVs, p.words_view, p.scan_view[src]};
        if (!upload_consts(d, st, 0, sv->sh.ir, kShaderVs, drv, sb) || !so_targets(d, nullptr, 0) ||
            !put3dv(d, true, kCmdDxSetShaderResources, views, 4) ||
            !so_targets(d, p.scan_res[src ^ 1], static_cast<uint32_t>(bytes)) || !res_use(d, *p.scan_res[src]))
            return false;
        if (!(inst > 1 ? put3d(d, true, kCmdDxDrawInstanced, segs, inst, 0u, 0u) : put3d(d, true, kCmdDxDraw, segs, 0u)))
            return false;
        ++p.stamp;
        res_wrote(*p.scan_res[src ^ 1]);
    }
    last = src;
    return so_off(d) && res_use(d, *p.scan_res[src]);
}

// The faces of a draw with one polygon mode and cull (draw() below). pass: kPassRaster, kPassCapture or both; own:
// a draw of the driver, which no query counts
bool draw_pass(SvgaDev& d, P::State& st, const P::Draw& dr, abi::PipeCull cull, abi::PipePolyMode mode, uint8_t pass,
               bool own) {
    Px& p = px(d);
    const Prims pr = topology(dr.prim);
    const P::IndexBuffer& ib = st.ib;
    const S::Module& fir = reinterpret_cast<Shader*>(st.fs)->ir;
    const bool raster = pass & kPassRaster, capture = pass & kPassCapture;
    const abi::PipePrim rp = raster_prim(st, dr.prim);
    uint8_t xk = expansion(p, st, rp, mode, reinterpret_cast<Shader*>(st.gs ? st.gs : st.vs)->ir, fir);
    // D3D counts the triangles of translated quads and polygons: the FS takes GL's primitive from their words
    bool fsw = !xk && !st.gs && tri_prim(dr.prim) && pr.translate && reads(fir, S::Sem::kPrimitiveId);
    // Stippled strips and loops the driver's GS draws: line lists with the segment's number in its strip as word
    bool scnt = xk == kExpandLines && (st.rs.flags & abi::kPipeRsLineStipple) && dr.prim != abi::PipePrim::kLines;
    // The driver's GS makes other primitives than GL captures and counts: GL's alone first, without rasterization
    if (raster && capture && (xk || fsw || scnt))
        return draw_pass(d, st, dr, cull, mode, kPassCapture, own) && draw_pass(d, st, dr, cull, mode, kPassRaster, own);
    if (!raster) xk = kExpandNone, fsw = scnt = false;
    const bool tgs = tri_expansion(xk) || fsw;
    const uint32_t full = ib.index_bytes == 2 ? 0xffffu : 0xffffffffu;
    // D3D10 cuts strips at the all-ones index only and knows neither byte indices nor restart in lists; the driver's
    // GS for triangles takes lists with a word per triangle
    const bool strip = dr.prim == abi::PipePrim::kLineStrip || dr.prim == abi::PipePrim::kTriangleStrip ||
                       dr.prim == abi::PipePrim::kLineStripAdj || dr.prim == abi::PipePrim::kTriangleStripAdj;
    // A GS takes the vertices of strip triangles in GL's order, which D3D's has with the last vertex convention only
    const bool tr = tgs || scnt || pr.translate ||
                    (dr.indexed && (ib.index_bytes == 1 || (ib.restart && (!strip || ib.restart_index != full)))) ||
                    (st.gs && dr.prim == abi::PipePrim::kTriangleStrip && provoking_first(st.rs, dr.prim));
    if (tr && adj_prim(dr.prim)) return false; // no lists of adjacent vertices from restart or byte indices
    Bound b;
    uint32_t topo = pr.topo, count = dr.count, first = dr.first, words = 0, segs = 0, longest = 0;
    bool indexed = dr.indexed;
    Res* ires = nullptr;
    uint32_t ifmt = ib.index_bytes == 2 ? 89u : 77u, ioff = 0; // R16_UINT, R32_UINT
    if (tr) {
        // Indices for whole primitives in the ring
        const uint8_t* src = nullptr;
        if (dr.indexed) {
            SysBo* bo = bo_at(d, ib.mem.vram, ib.mem.size);
            if (!bo || !bo_cpu_read(d, *bo)) return false;
            src = bo->cpu + (ib.mem.vram - bo->off);
            if (uint64_t{dr.first + dr.count} * ib.index_bytes > ib.mem.size) return false;
        }
        auto fetch = [&](uint32_t i) -> uint32_t {
            if (!src) return dr.first + i;
            const uint8_t* q = src + uint64_t{dr.first + i} * ib.index_bytes;
            return ib.index_bytes == 1 ? q[0] : ib.index_bytes == 2 ? uint32_t{q[0]} | q[1] << 8
                                                                     : uint32_t{q[0]} | q[1] << 8 | q[2] << 16 | uint32_t{q[3]} << 24;
        };
        // Edge flags by vertex id, a boundary edge where they lie outside their buffer (as the software pipe)
        const uint8_t* ef = nullptr;
        uint64_t ef_size = 0;
        if (tri_expansion(xk) && st.edge.on) {
            SysBo* bo = bo_at(d, st.edge.mem.vram, st.edge.mem.size);
            if (!bo || !bo_cpu_read(d, *bo)) return false;
            ef = bo->cpu + (st.edge.mem.vram - bo->off), ef_size = st.edge.mem.size;
        }
        const int64_t vbase = dr.indexed ? dr.base_vertex : 0;
        auto flag = [&](uint32_t v) -> uint32_t {
            const uint64_t at = static_cast<uint64_t>(static_cast<int64_t>(v) + vbase) * st.edge.stride;
            return !ef || at >= ef_size || ef[at] != 0 ? 1u : 0u;
        };
        gpu::Vec<uint32_t> run;
        uint32_t n = 0, nw = 0, prims = 0;
        // Restart splits the indices into runs, each expanded on its own
        const uint64_t most = tgs ? uint64_t{dr.count} * 3 : scnt ? uint64_t{dr.count} * 2
                                                          : uint64_t{expanded(dr.prim, dr.count)} + uint64_t{dr.count} * 2;
        const bool wd = tgs || scnt;
        if ((most + (wd ? dr.count : 0)) * 4 > kRingBytes / 2) return false; // UNVERIFIED limit: larger ones need a BO
        uint32_t woff = 0;
        uint8_t* wdst = wd ? ring_alloc(d, dr.count * 4u, woff) : nullptr;
        uint8_t* dst = !wd || wdst ? ring_alloc(d, static_cast<uint32_t>(most * 4), ioff) : nullptr;
        if (!dst) return false;
        auto put = [&](uint32_t v) {
            __builtin_memcpy(dst + 4u * n++, &v, 4); // little-endian hosts; BE: open (docs/coding-style.md)
        };
        auto put_tri = [&](uint32_t a, uint32_t bb, uint32_t c, uint32_t edges, uint32_t prim) {
            const uint32_t w = edges | (prims + prim) << 3;
            put(a), put(bb), put(c), __builtin_memcpy(wdst + 4u * nw++, &w, 4);
        };
        const bool pfirst = provoking_first(st.rs, dr.prim);
        for (uint32_t i = 0; i <= dr.count; ++i) {
            const bool end = i == dr.count;
            const uint32_t v = end ? 0u : fetch(i);
            if (end || (dr.indexed && ib.restart && v == ib.restart_index)) {
                const uint32_t rn = static_cast<uint32_t>(run.size());
                if (tgs) outline(dr.prim, pfirst, run.data(), rn, [&](uint32_t k) { return flag(run[k]); }, put_tri);
                else if (scnt && rn >= 2) { // the segments of the strip, a loop's closing one last
                    const uint32_t ns = dr.prim == abi::PipePrim::kLineLoop ? rn : rn - 1;
                    for (uint32_t k = 0; k < ns; ++k) put(run[k]), put(run[(k + 1) % rn]), __builtin_memcpy(wdst + 4u * nw++, &k, 4);
                    longest = ns > longest ? ns : longest;
                } else if (!scnt) expand(dr.prim, pfirst, run.data(), rn, put);
                prims += gl_prims(dr.prim, rn);
                run.clear();
            } else if (!run.push(v)) return false;
        }
        if (!ring_push(d, p.ring_vb, ioff, n * 4u) || (nw && !ring_push(d, p.ring_vb, woff, nw * 4u))) return false;
        ires = p.ring_vb, ifmt = 77u, indexed = true, count = n, first = 0, words = woff / 4u, segs = nw;
        topo = tgs || dr.prim == abi::PipePrim::kTriangleStrip ? kPrimTriList : scnt ? kPrimLineList : topo;
        if (!count) return true;
    }
    // UNVERIFIED: SV_VertexID counts without BaseVertexLocation and StartVertexLocation (as Mesa's svga assumes)
    const uint32_t vid_bias = dr.indexed ? static_cast<uint32_t>(dr.base_vertex) : tr ? 0u : dr.first;
    StripPass sp;
    sp.segs = segs;
    if (scnt && !strip_scan(d, st, dr, vid_bias, cull, mode, words, ioff, segs, longest, sp.view)) return false;
    if (scnt) sp.view = px(d).scan_view[sp.view];
    // Passes without rasterization: an empty scissor rectangle (no samples pass, none count)
    const bool scissor_en = st.scissor_en;
    const P::Rect scissor = st.scissor;
    if (!raster) st.scissor_en = true, st.scissor = {0, 0, 0, 0};
    const bool set = draw_state(d, st, rp, vid_bias, b, cull, mode, xk, words, fsw, scnt ? &sp : nullptr,
                                scnt && dr.instances > 1, capture && !own);
    st.scissor_en = scissor_en, st.scissor = scissor;
    if (!set) return false;
    if (indexed && !tr) {
        ires = buffer_res(d, ib.mem, kBufFlags, ioff);
        if (!ires || !b.add(ires)) return false;
    }
    if (!put3d(d, true, kCmdDxSetTopology, topo)) return false;
    if (indexed && !put3d(d, true, kCmdDxSetIndexBuffer, ires->sid, ifmt, ioff)) return false;
    if (indexed) p.ib_sid = ires->sid;
    const uint32_t counts = own ? 0u : (raster && st.count_samples ? kQueryOcc : 0u) | (capture && st.count_prims ? kQueryPrims | (st.gs ? kQueryGs : 0u) : 0u);
    if (!use_all(d, b) || !query_sync(d, counts)) return false;
    const uint32_t start = tr ? 0u : first;
    bool ok;
    if (dr.instances > 1 || dr.base_instance)
        ok = indexed ? put3d(d, true, kCmdDxDrawIndexedInstanced, count, dr.instances, start, static_cast<uint32_t>(dr.base_vertex),
                             dr.base_instance)
                     : put3d(d, true, kCmdDxDrawInstanced, count, dr.instances, start, dr.base_instance);
    else ok = indexed ? put3d(d, true, kCmdDxDrawIndexed, count, start, static_cast<uint32_t>(dr.base_vertex))
                      : put3d(d, true, kCmdDxDraw, count, start);
    if (!ok) return false;
    ++p.draws, ++p.stamp;
    for (uint32_t i = 0; i < b.nw; ++i) res_wrote(*b.wrote[i]);
    return true;
}

// D3D10 has one stencil reference and mask and one fill mode for both faces: GL's that differ per face draw the front
// faces, then the back faces (face_passes()). Stream output and primitive queries take GL's primitives before culling
// and rasterizer discard (GL 4.6 sections 13.3 and 14.1), once: a captured pass of its own where the draw is not
// rasterized or rasterized twice
bool draw_passes(SvgaDev& d, P::State& st, const P::Draw& dr, bool own) {
    if (!dr.count || !dr.instances) return true;
    const bool capture = !own && (st.so.nbuf || st.count_prims);
    const abi::PipePrim rp = raster_prim(st, dr.prim);
    const bool raster = !(st.rs.flags & abi::kPipeRsDiscard) && !(tri_prim(rp) && st.rs.cull == abi::PipeCull::kFrontAndBack);
    const bool two = raster && face_passes(st, rp);
    if (capture && (!raster || two) && !draw_pass(d, st, dr, abi::PipeCull::kNone, st.rs.poly_front, kPassCapture, own))
        return false;
    if (!raster) return true; // culling leaves points and lines
    // Multisample rasterization ignores LINE_SMOOTH (GL 4.6 section 14.5.4)
    const uint32_t flags = st.rs.flags;
    if (P::target_samples(st) > 1 && (flags & abi::kPipeRsMultisample)) st.rs.flags &= ~abi::kPipeRsLineSmooth;
    const uint8_t pass = capture && !two ? kPassAll : kPassRaster;
    bool ok = true;
    for (uint32_t face = 0; face < (two ? 2u : 1u) && ok; ++face) {
        const abi::PipeCull cull = two ? (face ? abi::PipeCull::kFront : abi::PipeCull::kBack) : st.rs.cull;
        ok = draw_pass(d, st, dr, cull, cull == abi::PipeCull::kFront ? st.rs.poly_back : st.rs.poly_front, pass, own);
    }
    st.rs.flags = flags;
    return ok;
}

bool draw_gl(SvgaDev& d, P::State& st, const P::Draw& dr, bool own) {
    if (!d.gb.px || !supported(px(d), st, dr)) return false;
    // Stream output from the ranges' starts also when nothing is drawn: appends go on from there
    const uint32_t drawn = px(d).draws;
    return draw_passes(d, st, dr, own) && (own || !st.so.nbuf || st.so.append || px(d).draws != drawn || so_bind(d, st.so, nullptr));
}

bool draw(FbDev* self, P::State& st, const P::Draw& dr) { return draw_gl(dev(self), st, dr, false); }


// --- clears, copies and texture transfers ---

// The clear rectangle: a strip of four vertices from SV_VertexID at the depth of VS constant 0, every target's value
// from FS constant buffer 0 as it is (float bits, or the integers of integer targets)
bool clear_shaders(FbDev* self) {
    Px& p = px(dev(self));
    if (p.clear_vs && p.clear_fs) return true;
    S::Module vs, fs;
    vs.stage = S::Stage::kVertex, fs.stage = S::Stage::kFragment;
    const uint32_t vid = vs.input(S::Sem::kVertexId, 0, S::Interp::kFlat, 1), pos = vs.output(S::Sem::kPosition);
    vs.cbuf(0, 1);
    const uint32_t t = vs.temp();
    // x = (vid & 1) * 2 - 1, y = (vid >> 1) * 2 - 1, z from the constants, w = 1
    vs.emit(S::Op::kAnd, S::rdst(t, 1), S::isrc(vid, S::swz(0, 0, 0, 0)), S::msrc(vs.imm_u(1, 0, 0, 0)));
    vs.emit(S::Op::kUShr, S::rdst(t, 2), S::isrc(vid, S::swz(0, 0, 0, 0)), S::msrc(vs.imm_u(1, 1, 1, 1)));
    vs.emit(S::Op::kU2F, S::rdst(t, 3), S::rsrc(t));
    vs.emit(S::Op::kMad, S::odst(pos, 3), S::rsrc(t), S::msrc(vs.imm_f(2, 2, 0, 0)), S::msrc(vs.imm_f(-1, -1, 0, 0)));
    vs.emit(S::Op::kMov, S::odst(pos, 12), S::csrc(0, 0, S::swz(0, 0, 0, 1)));
    fs.cbuf(0, P::kMaxTargets);
    for (uint32_t i = 0; i < P::kMaxTargets; ++i)
        fs.emit(S::Op::kMov, S::odst(fs.output(S::Sem::kColor, static_cast<uint8_t>(i))), S::csrc(0, i));
    if (vs.failed() || fs.failed()) return false;
    if (!p.clear_vs) p.clear_vs = shader_create(self, vs);
    if (!p.clear_fs) p.clear_fs = shader_create(self, fs);
    return p.clear_vs && p.clear_fs;
}

bool clear_draw(FbDev* self, const P::State& st, const P::Clear& c) {
    if (!clear_shaders(self)) return false;
    Px& p = px(dev(self));
    P::State* cs = usr::make<P::State>(); // large: not on the stack
    if (!cs) return false;
    const bool nomask = c.mask & abi::kPipeClearNoMasks;
    cs->ncolor = st.ncolor, cs->zs = st.zs, cs->stencil = st.stencil;
    uint32_t w = 0, h = 0;
    float colors[4 * P::kMaxTargets] = {};
    for (uint32_t i = 0; i < st.ncolor; ++i) {
        cs->color[i] = st.color[i];
        if (!st.color[i].valid()) continue;
        w = st.color[i].width, h = st.color[i].height;
        cs->blend[i].color_mask = !(c.mask & abi::kPipeClearColor) ? 0 : nomask ? 15 : st.blend[i].color_mask;
        if (P::fmt_is_integer(st.color[i].fmt)) __builtin_memcpy(colors + 4 * i, c.color_bits, 16);
        else __builtin_memcpy(colors + 4 * i, c.color, 16);
    }
    if (st.zs.valid()) w = st.zs.width, h = st.zs.height;
    const bool depth = (c.mask & abi::kPipeClearDepth) && st.zs.valid() && P::fmt_info(st.zs.fmt).kind == P::kDepth;
    const bool stencil = (c.mask & abi::kPipeClearStencil) && st.zs.valid() && P::fmt_has_stencil(st.zs.fmt);
    cs->ds.depth_test = depth, cs->ds.depth_write = depth && (nomask || st.ds.depth_write);
    cs->ds.depth_func = abi::PipeCompare::kAlways;
    if (stencil) {
        cs->ds.stencil = true;
        P::Stencil& s = cs->ds.front;
        s.func = abi::PipeCompare::kAlways, s.zpass = s.zfail = s.fail = abi::PipeStencilOp::kReplace;
        s.ref = c.stencil, s.mask = 0xff, s.writemask = nomask ? 0xff : st.ds.front.writemask;
        cs->ds.back = s;
    }
    const float z[4] = {c.depth < 0.0f ? 0.0f : c.depth > 1.0f ? 1.0f : c.depth, 1, 0, 0};
    cs->cb[0][0].cpu = reinterpret_cast<const uint8_t*>(z), cs->cb[0][0].bytes = 16;
    cs->cb[P::kStageFs][0].cpu = reinterpret_cast<const uint8_t*>(colors), cs->cb[P::kStageFs][0].bytes = sizeof(colors);
    cs->vs = p.clear_vs, cs->fs = p.clear_fs;
    cs->vp = {0, 0, static_cast<float>(w), static_cast<float>(h), 0, 1};
    cs->scissor_en = st.scissor_en, cs->scissor = st.scissor;
    cs->rs.flags = abi::kPipeRsClipHalfZ | abi::kPipeRsFrontCcw;
    P::Draw dr;
    dr.prim = abi::PipePrim::kTriangleStrip, dr.count = 4;
    const bool ok = draw_gl(dev(self), *cs, dr, true);
    usr::destroy(cs);
    return ok;
}

// Whole views without masks clear on the device; the rest draws a rectangle with the clear's values
bool clear(FbDev* self, P::State& st, const P::Clear& c) {
    SvgaDev& d = dev(self);
    if (!d.gb.px) return false;
    uint32_t level, layer;
    auto full = [&](const P::Surface& s) {
        return !st.scissor_en || (st.scissor.x == 0 && st.scissor.y == 0 && st.scissor.w >= s.width && st.scissor.h >= s.height);
    };
    const bool nomask = c.mask & abi::kPipeClearNoMasks;
    const uint32_t zmask = c.mask & (abi::kPipeClearDepth | abi::kPipeClearStencil);
    bool fast = true;
    for (uint32_t i = 0; (c.mask & abi::kPipeClearColor) && i < st.ncolor; ++i)
        fast &= !st.color[i].valid() || (full(st.color[i]) && (nomask || (st.blend[i].color_mask & 15u) == 15u));
    if (zmask && st.zs.valid()) {
        fast &= full(st.zs) && (nomask || !(c.mask & abi::kPipeClearStencil) || st.ds.front.writemask == 0xff) &&
                (nomask || !(c.mask & abi::kPipeClearDepth) || st.ds.depth_write);
    }
    if (!fast) { // layered targets by rectangles on each layer (GL 4.6 section 9.8)
        uint32_t nl = st.zs.valid() && zmask ? st.zs.layers : 1u;
        for (uint32_t i = 0; i < st.ncolor; ++i)
            if (st.color[i].valid() && st.color[i].layers > nl) nl = st.color[i].layers;
        if (nl < 2) return clear_draw(self, st, c);
        P::State one = st;
        for (uint32_t l = 0; l < nl; ++l) {
            auto slice = [l](const P::Surface& s, P::Surface& o) {
                o = s;
                if (s.layers > l) o.layer = s.layer + l, o.layers = 1;
                else o.fmt = PipeFmt::kNone;
            };
            for (uint32_t i = 0; i < st.ncolor; ++i) slice(st.color[i], one.color[i]);
            slice(st.zs, one.zs), slice(st.stencil, one.stencil);
            if (!clear_draw(self, one, c)) return false;
        }
        return true;
    }
    if (c.mask & abi::kPipeClearColor)
        for (uint32_t i = 0; i < st.ncolor; ++i) {
            const P::Surface& s = st.color[i];
            if (!s.valid()) continue;
            Res* r = target_res(d, s, level, layer);
            if (!r || !res_use(d, *r)) return false;
            const bool integer = P::fmt_is_integer(s.fmt);
            uint32_t w[4];
            for (uint32_t k = 0; k < 4; ++k) w[k] = integer ? fb32(static_cast<float>(c.color_bits[k])) : fb32(c.color[k]);
            for (uint32_t l = 0; l < (s.layers ? s.layers : 1); ++l) {
                const uint32_t v = rtv(d, *r, level, layer + l);
                if (v == kInvalidId || !put3d(d, true, kCmdDxClearRenderTargetView, v, w[0], w[1], w[2], w[3])) return false;
            }
            res_wrote(*r);
        }
    if (zmask && st.zs.valid()) {
        Res* r = target_res(d, st.zs, level, layer);
        const uint32_t v = r ? dsv(d, *r, level, layer, st.zs.layers ? st.zs.layers : 1u) : kInvalidId;
        if (v == kInvalidId || !res_use(d, *r)) return false;
        // D:572-577, flags: depth 1, stencil 2; every layer of the view
        const uint32_t flags = (c.mask & abi::kPipeClearDepth ? 1u : 0u) | (c.mask & abi::kPipeClearStencil ? 2u : 0u);
        if (!put3d(d, true, kCmdDxClearDepthStencilView, flags | uint32_t{c.stencil} << 16, v, fb32(c.depth))) return false;
        res_wrote(*r);
    }
    return true;
}

// --- blits ---

// The rectangle of a blit: a strip from SV_VertexID with texture coordinates (u0, v0) + (vid & 1, vid >> 1) * (du, dv) of
// VS constant 0. Linear filters sample unit 0 there; nearest ones fetch the texel of each pixel centre in integers:
// base + sign * (((2 (p - d0) + 1) * size + bias) / den) per axis from FS constants (d0, size), (den, bias), (base, sign)
// dim: 0 2D, 1 2D array (also a face of a cube map, viewed as one), 2 a slice of a 3D texture (FS constants row 3: the
// slice for texel fetches, its centre in texture coordinates for filtering)
P::Shader* blit_fs(FbDev* self, uint32_t kind, uint32_t dim) {
    Px& p = px(dev(self));
    P::Shader*& sh = p.blit_fs[kind][dim];
    if (sh) return sh;
    S::Module fs;
    fs.stage = S::Stage::kFragment;
    const uint32_t o = fs.output(S::Sem::kColor, 0);
    const S::TexTarget target = dim == 2 ? S::TexTarget::k3D : dim ? S::TexTarget::k2DArray : S::TexTarget::k2D;
    fs.sampler(0, target, kind == 1 ? S::TexRet::kUint : kind == 2 ? S::TexRet::kInt : S::TexRet::kFloat);
    const uint32_t t = fs.temp();
    fs.emit(S::Op::kMov, S::rdst(t), S::msrc(fs.imm_u(0, 0, 0, 0)));
    if (kind == 3) {
        const uint32_t tc = fs.input(S::Sem::kGeneric, 0, S::Interp::kNoPerspective, 3);
        fs.emit(S::Op::kMov, S::rdst(t, 3), S::isrc(tc));
        if (dim == 2) fs.cbuf(0, 4), fs.emit(S::Op::kMov, S::rdst(t, 4), S::csrc(0, 3, S::swz(1, 1, 1, 1)));
        S::Inst& i = fs.emit(S::Op::kTex, S::odst(o), S::rsrc(t));
        i.unit = 0, i.target = target;
    } else {
        const uint32_t fc = fs.input(S::Sem::kFragCoord, 0, S::Interp::kNoPerspective, 3);
        fs.cbuf(0, dim == 2 ? 4 : 3);
        const S::Src lo = S::csrc(0, 0), mid = S::csrc(0, 1), hi = S::csrc(0, 2);
        fs.emit(S::Op::kF2U, S::rdst(t, 3), S::isrc(fc));
        fs.emit(S::Op::kISub, S::rdst(t, 3), S::rsrc(t), lo);
        fs.emit(S::Op::kIMul, S::rdst(t, 3), S::rsrc(t), S::msrc(fs.imm_u(2, 2, 2, 2)));
        fs.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(t), S::msrc(fs.imm_u(1, 1, 1, 1)));
        fs.emit(S::Op::kIMul, S::rdst(t, 3), S::rsrc(t), S::swizzled(lo, S::swz(2, 3, 2, 3)));
        fs.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(t), S::swizzled(mid, S::swz(2, 3, 2, 3)));
        fs.emit(S::Op::kUDiv, S::rdst(t, 3), S::rsrc(t), mid);
        fs.emit(S::Op::kIMul, S::rdst(t, 3), S::rsrc(t), S::swizzled(hi, S::swz(2, 3, 2, 3)));
        fs.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(t), hi);
        fs.emit(S::Op::kMov, S::rdst(t, 4), dim == 2 ? S::csrc(0, 3, S::swz(0, 0, 0, 0)) : S::msrc(fs.imm_u(0, 0, 0, 0)));
        S::Inst& i = fs.emit(S::Op::kTxf, S::odst(o), S::rsrc(t), S::msrc(fs.imm_u(0, 0, 0, 0)));
        i.unit = 0, i.target = target;
    }
    if (fs.failed()) return nullptr;
    return sh = shader_create(self, fs);
}

P::Shader* blit_vs(FbDev* self) {
    Px& p = px(dev(self));
    if (p.blit_vs) return p.blit_vs;
    S::Module vs;
    vs.stage = S::Stage::kVertex;
    const uint32_t vid = vs.input(S::Sem::kVertexId, 0, S::Interp::kFlat, 1), pos = vs.output(S::Sem::kPosition);
    const uint32_t tc = vs.output(S::Sem::kGeneric, 0, 3);
    vs.cbuf(0, 1);
    const uint32_t t = vs.temp();
    vs.emit(S::Op::kAnd, S::rdst(t, 1), S::isrc(vid, S::swz(0, 0, 0, 0)), S::msrc(vs.imm_u(1, 0, 0, 0)));
    vs.emit(S::Op::kUShr, S::rdst(t, 2), S::isrc(vid, S::swz(0, 0, 0, 0)), S::msrc(vs.imm_u(1, 1, 1, 1)));
    vs.emit(S::Op::kU2F, S::rdst(t, 3), S::rsrc(t));
    vs.emit(S::Op::kMad, S::odst(pos, 3), S::rsrc(t), S::msrc(vs.imm_f(2, 2, 0, 0)), S::msrc(vs.imm_f(-1, -1, 0, 0)));
    vs.emit(S::Op::kMov, S::odst(pos, 12), S::msrc(vs.imm_f(0, 0, 0, 1)));
    vs.emit(S::Op::kMad, S::odst(tc, 3), S::rsrc(t), S::csrc(0, 0, S::swz(2, 3, 2, 3)), S::csrc(0, 0));
    if (vs.failed()) return nullptr;
    return p.blit_vs = shader_create(self, vs);
}

bool blit(FbDev* self, const P::Surface& dst, const P::Rect& dr, const P::Surface& src, const P::Rect& sr, abi::PipeFilter filter,
          bool mirror_x, bool mirror_y) {
    SvgaDev& d = dev(self);
    if (!d.gb.px || src.samples > 1 || dst.samples > 1) return false; // resolves: blit_region
    if (!dr.w || !dr.h || !sr.w || !sr.h) return true;
    uint32_t dl, dlay, sl, slay;
    Res* rd = target_res(d, dst, dl, dlay);
    Res* rs = rd ? target_res(d, src, sl, slay) : nullptr;
    if (!rd || !rs) return false;
    const bool same = rd == rs && dl == sl && dlay == slay;
    if (dst.fmt == src.fmt && dr.w == sr.w && dr.h == sr.h && !mirror_x && !mirror_y) {
        if (same && dr.x < sr.x + sr.w && sr.x < dr.x + dr.w && dr.y < sr.y + sr.h && sr.y < dr.y + dr.h) return false;
        // D:581-587 PRED_COPY_REGION: subresources are layer * levels + level, volume slices are z
        const bool dv = rd->desc.flags & kSurfVolume, sv = rs->desc.flags & kSurfVolume;
        const uint32_t dsub = (dv ? 0 : dlay) * rd->desc.levels + dl, ssub = (sv ? 0 : slay) * rs->desc.levels + sl;
        if (!res_use(d, *rs) || !res_use(d, *rd) ||
            !put3d(d, true, kCmdDxPredCopyRegion, rd->sid, dsub, rs->sid, ssub, dr.x, dr.y, dv ? dlay : 0u, dr.w, dr.h, 1u, sr.x,
                   sr.y, sv ? slay : 0u))
            return false;
        res_wrote(*rd);
        return true;
    }
    // Scaled, mirrored or converting: a draw sampling the source, a texture of the driver's layout. A face of a cube
    // map through a 2D array view of it (D3D11 allows these of cube resources), a slice of a 3D texture as itself
    using T = abi::PipeTexTarget;
    const P::FmtInfo& si = P::fmt_info(src.fmt);
    const bool cube = src.target == T::kCube || src.target == T::kCubeArray, vol = src.target == T::k3D;
    if (same || src.tiling || src.driver_zs || (src.target != T::k2D && src.target != T::k2DArray && !cube && !vol) ||
        si.kind == P::kDepth || P::fmt_info(dst.fmt).kind == P::kDepth || P::fmt_is_integer(src.fmt) != P::fmt_is_integer(dst.fmt))
        return false;
    const bool scaled = dr.w != sr.w || dr.h != sr.h;
    const bool lin = filter == abi::PipeFilter::kLinear && scaled && !P::fmt_is_integer(src.fmt);
    const uint32_t kind = lin ? 3 : si.kind == P::kUint ? 1 : si.kind == P::kSint ? 2 : 0;
    const uint32_t dim = vol ? 2 : src.target == T::k2DArray || cube ? 1 : 0;
    P::Shader* vs = blit_vs(self);
    P::Shader* fs = vs ? blit_fs(self, kind, dim) : nullptr;
    P::State* bs = fs ? usr::make<P::State>() : nullptr;
    if (!bs) return false;
    bs->ncolor = 1, bs->color[0] = dst, bs->vs = vs, bs->fs = fs;
    bs->vp = {static_cast<float>(dr.x), static_cast<float>(dr.y), static_cast<float>(dr.w), static_cast<float>(dr.h), 0, 1};
    bs->rs.flags = abi::kPipeRsClipHalfZ | abi::kPipeRsFrontCcw;
    P::TexBinding& tb = bs->tex[P::kStageFs][0];
    tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.target = cube ? T::k2DArray : src.target, tb.tex.width = src.tex_width;
    tb.tex.height = src.tex_height, tb.tex.depth = src.depth, tb.tex.levels = src.levels, tb.tex.driver_layout = true;
    tb.tex.base_level = tb.tex.max_level = sl, tb.tex.first_layer = slay, tb.tex.layers = vol ? 0 : 1;
    if (cube) tb.tex.storage_target = src.target;
    tb.samp.min = tb.samp.mag = lin ? abi::PipeFilter::kLinear : abi::PipeFilter::kNearest, tb.samp.mip = abi::PipeMipFilter::kNone;
    for (auto& w : tb.samp.wrap) w = abi::PipeWrap::kClampToEdge;
    // Source rectangle in the level's normalized coordinates, a mirrored axis from its far edge
    const float lw = static_cast<float>(src.width), lh = static_cast<float>(src.height);
    float u0 = static_cast<float>(sr.x) / lw, u1 = static_cast<float>(sr.x + sr.w) / lw;
    float v0 = static_cast<float>(sr.y) / lh, v1 = static_cast<float>(sr.y + sr.h) / lh;
    if (mirror_x) { const float x = u0; u0 = u1, u1 = x; }
    if (mirror_y) { const float y = v0; v0 = v1, v1 = y; }
    const float c[4] = {u0, v0, u1 - u0, v1 - v0};
    bs->cb[0][0].cpu = reinterpret_cast<const uint8_t*>(c), bs->cb[0][0].bytes = 16;
    // Nearest texels: a mirrored axis counts down from its far edge, floor(s1 - q) = s1 - ceil(q)
    const uint32_t ld = src.depth >> sl ? src.depth >> sl : 1u;
    const uint32_t f[16] = {dr.x, dr.y, sr.w, sr.h, 2 * dr.w, 2 * dr.h, mirror_x ? 2 * dr.w - 1 : 0u, mirror_y ? 2 * dr.h - 1 : 0u,
                            mirror_x ? sr.x + sr.w : sr.x, mirror_y ? sr.y + sr.h : sr.y, mirror_x ? ~0u : 1u,
                            mirror_y ? ~0u : 1u, slay, fb32((2.0f * static_cast<float>(slay) + 1) / (2.0f * static_cast<float>(ld)))};
    bs->cb[P::kStageFs][0].cpu = reinterpret_cast<const uint8_t*>(f), bs->cb[P::kStageFs][0].bytes = sizeof(f);
    P::Draw dw;
    dw.prim = abi::PipePrim::kTriangleStrip, dw.count = 4;
    const bool ok = draw_gl(dev(self), *bs, dw, true);
    usr::destroy(bs);
    return ok;
}

// Resolve: the average of n samples of a 2D (array) layer, sample 0 of integers (GL 4.6 section 18.3.2). FS constants
// row 0: the source pixel minus the target pixel
P::Shader* resolve_fs(FbDev* self, uint32_t kind, uint32_t n) {
    Px& p = px(dev(self));
    P::Shader*& sh = p.resolve_fs[kind][__builtin_ctz(n) - 1];
    if (sh) return sh;
    S::Module fs;
    fs.stage = S::Stage::kFragment;
    const uint32_t o = fs.output(S::Sem::kColor, 0);
    fs.sampler(0, S::TexTarget::k2DMSArray, kind == 1 ? S::TexRet::kUint : kind == 2 ? S::TexRet::kInt : S::TexRet::kFloat);
    const uint32_t fc = fs.input(S::Sem::kFragCoord, 0, S::Interp::kNoPerspective, 3);
    fs.cbuf(0, 1);
    const uint32_t t = fs.temp(), v = fs.temp(), acc = fs.temp();
    fs.emit(S::Op::kMov, S::rdst(t), S::msrc(fs.imm_u(0, 0, 0, 0)));
    fs.emit(S::Op::kF2U, S::rdst(t, 3), S::isrc(fc));
    fs.emit(S::Op::kIAdd, S::rdst(t, 3), S::rsrc(t), S::csrc(0, 0));
    const uint32_t ns = kind ? 1 : n;
    for (uint32_t i = 0; i < ns; ++i) {
        S::Inst& f = fs.emit(S::Op::kTxf, S::rdst(i ? v : acc), S::rsrc(t), S::msrc(fs.imm_u(i, i, i, i)));
        f.unit = 0, f.target = S::TexTarget::k2DMSArray;
        if (i) fs.emit(S::Op::kAdd, S::rdst(acc), S::rsrc(acc), S::rsrc(v));
    }
    const float k = 1.0f / static_cast<float>(ns);
    if (kind) fs.emit(S::Op::kMov, S::odst(o), S::rsrc(acc));
    else fs.emit(S::Op::kMul, S::odst(o), S::rsrc(acc), S::msrc(fs.imm_f(k, k, k, k)));
    if (fs.failed()) return nullptr;
    return sh = shader_create(self, fs);
}

// Resolves of multisampled colour: rectangles of one size, unmirrored (GL 4.6 section 18.3.2). Whole surfaces of one
// non-integer format with DX_RESOLVE_COPY (D:677-683), others by a draw of the average
bool blit_region(FbDev* self, const P::Surface& dst, const P::Surface& src, const P::Blit& b) {
    SvgaDev& d = dev(self);
    if (!d.gb.px || src.samples <= 1 || dst.samples > 1 || b.mask != abi::kPipeBlitColor) return false;
    const int32_t w = b.dst[2] - b.dst[0], h = b.dst[3] - b.dst[1];
    if (w != b.src[2] - b.src[0] || h != b.src[3] - b.src[1] || w <= 0 || h <= 0) return false;
    const P::FmtInfo& si = P::fmt_info(src.fmt);
    if (si.kind == P::kDepth || P::fmt_info(dst.fmt).kind == P::kDepth || P::fmt_is_integer(src.fmt) != P::fmt_is_integer(dst.fmt))
        return false;
    uint32_t dl, dlay, sl, slay;
    Res* rd = target_res(d, dst, dl, dlay);
    Res* rs = rd ? target_res(d, src, sl, slay) : nullptr;
    if (!rd || !rs) return false;
    const bool whole = !b.dst[0] && !b.dst[1] && !b.src[0] && !b.src[1] && static_cast<uint32_t>(w) == dst.width &&
                       static_cast<uint32_t>(h) == dst.height && dst.width == src.width && dst.height == src.height &&
                       !b.clip.x && !b.clip.y && b.clip.w >= dst.width && b.clip.h >= dst.height;
    if (whole && rd->desc.fmt == rs->desc.fmt && !P::fmt_is_integer(src.fmt)) {
        if (!res_use(d, *rs) || !res_use(d, *rd) ||
            !put3d(d, true, kCmdDxResolveCopy, rd->sid, dlay * rd->desc.levels + dl, rs->sid, slay, rd->desc.fmt))
            return false;
        res_wrote(*rd);
        return true;
    }
    using T = abi::PipeTexTarget;
    const uint32_t kind = si.kind == P::kUint ? 1 : si.kind == P::kSint ? 2 : 0;
    P::Shader* vs = blit_vs(self);
    P::Shader* fs = vs ? resolve_fs(self, kind, src.samples) : nullptr;
    P::State* bs = fs ? usr::make<P::State>() : nullptr;
    if (!bs) return false;
    bs->ncolor = 1, bs->color[0] = dst, bs->vs = vs, bs->fs = fs;
    bs->vp = {static_cast<float>(b.dst[0]), static_cast<float>(b.dst[1]), static_cast<float>(w), static_cast<float>(h), 0, 1};
    bs->scissor_en = true, bs->scissor = b.clip;
    bs->rs.flags = abi::kPipeRsClipHalfZ | abi::kPipeRsFrontCcw;
    P::TexBinding& tb = bs->tex[P::kStageFs][0];
    tb.tex.mem = src.mem, tb.tex.fmt = src.fmt, tb.tex.target = T::k2DMSArray, tb.tex.width = src.tex_width;
    tb.tex.height = src.tex_height, tb.tex.depth = src.depth, tb.tex.levels = 1, tb.tex.driver_layout = true;
    tb.tex.samples = src.samples, tb.tex.first_layer = slay, tb.tex.layers = 1;
    tb.tex.storage_target = src.target == T::k2DArray || src.target == T::k2DMSArray ? T::k2DArray : T::k2D;
    const float c[4] = {};
    bs->cb[0][0].cpu = reinterpret_cast<const uint8_t*>(c), bs->cb[0][0].bytes = 16;
    const uint32_t f[4] = {static_cast<uint32_t>(b.src[0] - b.dst[0]), static_cast<uint32_t>(b.src[1] - b.dst[1]), 0u, 0u};
    bs->cb[P::kStageFs][0].cpu = reinterpret_cast<const uint8_t*>(f), bs->cb[P::kStageFs][0].bytes = sizeof(f);
    P::Draw dw;
    dw.prim = abi::PipePrim::kTriangleStrip, dw.count = 4;
    const bool ok = draw_gl(dev(self), *bs, dw, true);
    usr::destroy(bs);
    return ok;
}

// Writes and copies in order with the device's work: the pages once it is done with them
bool write(FbDev* self, uint64_t dst, const void* data, uint32_t bytes) {
    SvgaDev& d = dev(self);
    SysBo* bo = bo_at(d, dst, bytes);
    if (!bo || !bo_cpu_write(d, *bo, true)) return false;
    __builtin_memcpy(bo->cpu + (dst - bo->off), data, bytes);
    bo_cpu_wrote(*bo);
    return true;
}

bool copy(FbDev* self, uint64_t dst, uint64_t src, uint64_t bytes) {
    SvgaDev& d = dev(self);
    uint32_t doff, soff;
    SysBo* bd = bytes >> 32 ? nullptr : bo_at(d, dst, bytes);
    if (bd && bd == bo_at(d, src, bytes)) { // within one BO: the CPU, once the device is done with it
        if (!bo_cpu_read(d, *bd) || !bo_cpu_write(d, *bd, true)) return false;
        __builtin_memmove(bd->cpu + (dst - bd->off), bd->cpu + (src - bd->off), bytes);
        bo_cpu_wrote(*bd);
        return true;
    }
    Res* rd = bd ? buffer_res(d, P::Mem{dst, bytes}, kBufFlags, doff) : nullptr;
    Res* rs = rd ? buffer_res(d, P::Mem{src, bytes}, kBufFlags, soff) : nullptr;
    if (!rd || !rs || !res_use(d, *rs) || !res_use(d, *rd)) return false;
    // D:1590-1600 BUFFER_COPY {dest, src, destX, srcX, width}
    if (!put3d(d, true, kCmdDxBufferCopy, rd->sid, rs->sid, doff, soff, static_cast<uint32_t>(bytes))) return false;
    res_wrote(*rd);
    return true;
}

uint64_t tex_size(FbDev* self, const P::Texture& t) {
    const ResDesc r = tex_desc(dev(self), t);
    const uint32_t bytes = r.fmt && dev(self).gb.px ? res_bytes(r) : ~0u;
    return bytes == ~0u ? 0 : (uint64_t{bytes} + kPage - 1) & ~uint64_t{kPage - 1};
}

uint64_t tex_align(FbDev*, const P::Texture&) { return 64u << 10; }

uint64_t zs_size(FbDev* self, PipeFmt fmt, uint32_t w, uint32_t h, uint32_t samples) {
    P::Texture t;
    t.fmt = fmt, t.width = w, t.height = h, t.samples = samples ? samples : 1;
    return tex_size(self, t);
}

uint64_t zs_align(FbDev*, PipeFmt, uint32_t, uint32_t, uint32_t) { return 64u << 10; }

// The rows of a region of one image in the device layout
bool tex_rows(SvgaDev& d, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, SysBo*& bo, uint8_t*& at, uint32_t& pitch, uint32_t& row) {
    const ResDesc r = tex_desc(d, t);
    bo = r.fmt ? bo_at(d, t.mem.vram, 1) : nullptr;
    if (!bo || bo->off != t.mem.vram || level >= r.levels) return false;
    uint32_t bw, bh;
    const uint32_t bpb = fmt_block(r.fmt, bw, bh);
    const uint32_t slices = r.flags & kSurfVolume ? 1u : r.layers;
    const uint32_t img = layer < slices ? layer : 0, z = r.flags & kSurfVolume ? layer : 0;
    pitch = res_pitch(r, level);
    const uint32_t lh = ((r.h >> level ? r.h >> level : 1) + bh - 1) / bh;
    const uint64_t off = uint64_t{res_offset(r, level, img)} + uint64_t{z} * pitch * lh + uint64_t{y / bh} * pitch + x / bw * bpb;
    row = (w + bw - 1) / bw * bpb;
    (void)h;
    if (off + row > bo->bytes) return false;
    at = bo->cpu + off;
    return true;
}

bool tex_write(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
               uint32_t h, const void* data) {
    SvgaDev& d = dev(self);
    SysBo* bo;
    uint8_t* at;
    uint32_t pitch, row, bw, bh;
    if (!tex_rows(d, t, level, layer, x, y, w, h, bo, at, pitch, row) || !bo_cpu_write(d, *bo, true)) return false;
    (void)fmt_block(svga_fmt(t.fmt), bw, bh);
    const uint32_t rows = (h + bh - 1) / bh;
    if (at + uint64_t{rows - 1} * pitch + row > bo->cpu + bo->bytes) return false;
    for (uint32_t i = 0; i < rows; ++i) __builtin_memcpy(at + uint64_t{i} * pitch, static_cast<const uint8_t*>(data) + uint64_t{i} * row, row);
    bo_cpu_wrote(*bo);
    return true;
}

bool tex_read(FbDev* self, const P::Texture& t, uint32_t level, uint32_t layer, uint32_t x, uint32_t y, uint32_t w,
              uint32_t h, void* data) {
    SvgaDev& d = dev(self);
    SysBo* bo;
    uint8_t* at;
    uint32_t pitch, row, bw, bh;
    if (!tex_rows(d, t, level, layer, x, y, w, h, bo, at, pitch, row) || !bo_cpu_read(d, *bo)) return false;
    (void)fmt_block(svga_fmt(t.fmt), bw, bh);
    const uint32_t rows = (h + bh - 1) / bh;
    if (at + uint64_t{rows - 1} * pitch + row > bo->cpu + bo->bytes) return false;
    for (uint32_t i = 0; i < rows; ++i) __builtin_memcpy(static_cast<uint8_t*>(data) + uint64_t{i} * row, at + uint64_t{i} * pitch, row);
    return true;
}

bool sync_read(FbDev* self, uint64_t off, uint32_t, uint32_t, uint32_t, uint32_t) {
    SysBo* bo = bo_at(dev(self), off, 1);
    return bo && bo_cpu_read(dev(self), *bo);
}

uint32_t fmt_caps(FbDev* self, PipeFmt f) {
    SvgaDev& d = dev(self);
    const uint32_t s = svga_fmt(f), dx = s ? dxfmt(d, s) : 0u;
    uint32_t c = 0;
    if (!(dx & kDxFmtSupported)) return 0;
    if (dx & kDxFmtSample) c |= abi::kFmtCapTexture | abi::kFmtCapFilter;
    if (dx & (kDxFmtColorTarget | kDxFmtDepthTarget)) c |= abi::kFmtCapRender | (dx & kDxFmtColorTarget ? abi::kFmtCapBlend : 0u);
    if ((c & abi::kFmtCapRender) && (dx & kDxFmtMultisample) && d.gb.px && px(d).ms_counts > 1) c |= abi::kFmtCapMultisample;
    if (vertex_fmt(f) && P::fmt_is_vertex(f)) c |= abi::kFmtCapVertex;
    if (P::fmt_is_texel(f) && (dx & kDxFmtSample)) c |= abi::kFmtCapTexBuffer;
    return c;
}

bool dispatch_supported(FbDev* self, const P::State& st, const P::Dispatch& dp) {
    SvgaDev& d = dev(self);
    if (!d.gb.px || !px(d).sm5) return pipe_decline(*self, "compute needs SM5");
    if (!st.cs || !st.cs_ir || st.cs_ir->stage != S::Stage::kCompute) return pipe_decline(*self, "compute shader");
    if (!st.cs_ir->images.empty()) return pipe_decline(*self, "compute images");
    if (dp.indirect.size) {
        if (dp.indirect.size < 12 || (dp.indirect.vram & 3) || !bo_at(d, dp.indirect.vram, 12))
            return pipe_decline(*self, "dispatch indirect buffer");
    } else if (dp.groups[0] > 65535 || dp.groups[1] > 65535 || dp.groups[2] > 65535) {
        return pipe_decline(*self, "compute workgroup count");
    }
    for (const S::StorageBuf& sb : st.cs_ir->sbufs) {
        if (sb.binding >= kSm5Uavs) return pipe_decline(*self, "UAV slot", sb.binding);
        const P::Mem& m = st.sbuf[sb.binding];
        if (m.size < 4 || (m.vram & 3) || !bo_at(d, m.vram, m.size))
            return pipe_decline(*self, "storage buffer", sb.binding);
    }
    return true;
}

bool dispatch(FbDev* self, P::State& st, const P::Dispatch& dp) {
    SvgaDev& d = dev(self);
    if (!dispatch_supported(self, st, dp)) return false;
    Px& p = px(d);
    if (!dp.indirect.size && (!dp.groups[0] || !dp.groups[1] || !dp.groups[2])) return true;
    ++p.stamp;
    Bound b;
    Sm4Key key;
    sm4_key_init(key);
    key.sm41 = p.sm41, key.sm5 = p.sm5;

    // Bind CS constant buffers (driver CB row 0 = workgroup counts for kNumGroups)
    uint32_t cdrv[kSm4DriverVec4s * 4] = {};
    if (!dp.indirect.size) {
        cdrv[0] = dp.groups[0], cdrv[1] = dp.groups[1], cdrv[2] = dp.groups[2];
    } else {
        SysBo* ibo = bo_at(d, dp.indirect.vram, 12);
        if (ibo && bo_cpu_read(d, *ibo)) {
            const uint8_t* ptr = ibo->cpu + (dp.indirect.vram - ibo->off);
            for (uint32_t i = 0; i < 3; ++i) {
                uint32_t v = 0;
                __builtin_memcpy(&v, ptr + i * 4, 4);
                cdrv[i] = abi::le32_to_cpu(v);
            }
        }
    }
    if (!upload_consts(d, st, P::kStageCs, *st.cs_ir, kShaderCs, cdrv, b)) return false;
    if (!bind_textures(d, st, P::kStageCs, *st.cs_ir, kShaderCs, key, b)) return false;

    // Prepare raw UAV buffers and bind via DXSetCSUAViews
    uint32_t uavs[kSm5Uavs];
    Res* uav_res[kSm5Uavs] = {};
    bool uav_wr[kSm5Uavs] = {};
    uint32_t nuav = 0;
    for (uint32_t i = 0; i < kSm5Uavs; ++i) uavs[i] = kInvalidId;
    for (const S::StorageBuf& sb : st.cs_ir->sbufs) {
        const P::Mem& m = st.sbuf[sb.binding];
        uint32_t off = 0;
        Res* r = buffer_res(d, m, kSurfBindShaderResource, off, kSurfBindUaviewHi | kSurfBindRawViewsHi);
        if (!r || !b.add(r)) return false;
        const uint32_t uid = uav_buf(d, *r, off / 4u, static_cast<uint32_t>(m.size / 4u));
        if (uid == kInvalidId) return false;
        uavs[sb.binding] = uid, uav_res[sb.binding] = r, uav_wr[sb.binding] = sb.writes;
        if (sb.binding + 1u > nuav) nuav = sb.binding + 1u;
    }
    Res* ind_res = nullptr;
    uint32_t ind_off = 0;
    if (dp.indirect.size) {
        ind_res = buffer_res(d, dp.indirect, kSurfBindShaderResource, ind_off, kSurfDrawIndirectArgsHi);
        if (!ind_res || !b.add(ind_res)) return false;
    }

    Variant* cv = variant(d, *reinterpret_cast<Shader*>(st.cs), key);
    if (!cv || !bind_shader(d, kShaderCs, cv->shid)) return false;
    if (nuav) {
        uint32_t body[1 + kSm5Uavs];
        body[0] = 0;
        __builtin_memcpy(body + 1, uavs, nuav * 4u);
        __builtin_memcpy(p.bound_uav, uavs, nuav * 4u);
        if (!put3dv(d, true, kCmdDxSetCsUaViews, body, 1 + nuav)) return false;
    }
    const bool ok = ind_res ? put3d(d, true, kCmdDxDispatchIndirect, ind_res->sid, ind_off)
                            : put3d(d, true, kCmdDxDispatch, dp.groups[0], dp.groups[1], dp.groups[2]);
    if (!ok) return false;
    for (uint32_t i = 0; i < nuav; ++i)
        if (uav_res[i] && uav_wr[i]) res_wrote(*uav_res[i]);
    return true;
}

void caps(FbDev* self, abi::PipeCaps& c) {
    SvgaDev& d = dev(self);
    const bool sm41 = d.gb.px && px(d).sm41;
    const bool sm5 = d.gb.px && px(d).sm5;
    c.level = static_cast<uint32_t>(abi::PipeLevel::kSm4);
    c.hw_level = c.level;
    c.features = abi::kPipeFeatHw | abi::kPipeFeatVertexHw | abi::kPipeFeatFlowControl | abi::kPipeFeatVsTexture |
                 abi::kPipeFeatInteger | abi::kPipeFeatNpot | abi::kPipeFeatTex3d | abi::kPipeFeatTexCube |
                 abi::kPipeFeatTexArray | abi::kPipeFeatTexFloat | abi::kPipeFeatRtFloat | abi::kPipeFeatTexCompressed |
                 abi::kPipeFeatInstancing | abi::kPipeFeatIndepBlend | abi::kPipeFeatIndepEnable | abi::kPipeFeatDepthClamp |
                 abi::kPipeFeatShadow | abi::kPipeFeatTexOffset | abi::kPipeFeatTexRgtc | abi::kPipeFeatSrgb |
                 abi::kPipeFeatDepthFloat | abi::kPipeFeatDualSrc | abi::kPipeFeatStreamOut | abi::kPipeFeatFmtWide |
                 abi::kPipeFeatGeometry | abi::kPipeFeatCubeFaces | (sm41 ? abi::kPipeFeatTexCubeArray : 0u) |
                 (sm5 ? abi::kPipeFeatCompute : 0u);
    if (sm5) {
        c.max_cs_threads = 1024, c.max_cs_size_x = 1024, c.max_cs_size_y = 1024, c.max_cs_size_z = 64;
        c.max_cs_shared = 32768, c.max_cs_storage_bufs = kSm5Uavs;
    }
    c.features2 = abi::kPipeFeat2CullDistance | abi::kPipeFeat2SrgbRender;
    c.features2 |= abi::kPipeFeat2Tex3dTarget;
    // Multisampled textures fetched with ld2dms (SM4.1 as multisampling itself); no kPipeFeat2SampleShading, whose
    // interpolation ops are SM5
    if (d.gb.px && px(d).ms_counts > 1) c.features |= abi::kPipeFeatTexMs;
    const uint32_t tw = d.gb.devcaps.size() > kDevCapMaxTextureWidth ? d.gb.devcaps[kDevCapMaxTextureWidth] : 0u;
    c.max_tex_size = c.max_cube_size = tw ? tw : 8192u;
    c.max_tex3d_size = 2048u, c.max_layers = 512u; // D3D10 limits
    c.max_fs_units = c.max_vs_units = kSm4Units, c.max_tex_bindings = kSm4Units;
    c.max_targets = 8, c.max_attribs = 16, c.max_varyings = sm41 ? 32u : 16u, c.max_cbuf_vec4s = 4096;
    c.max_point_size = c.max_line_width = fb32(4096.0f); // the driver's GS, as the software pipe
    c.sample_counts = d.gb.px ? px(d).ms_counts : 1u, c.max_aniso = 16;
    c.samples_bits = 64; // OCCLUSION64 (query.cc)
    c.max_texel_buffer = 1u << 27; // D3D10_REQ_BUFFER_RESOURCE_TEXEL_COUNT_2_TO_EXP
    c.max_clip_distances = 8; // D3D10_CLIP_OR_CULL_DISTANCE_COUNT; SVGA3D_DEVCAP_MAX_CLIP_PLANES is of the SM3 path
    c.max_xfb_components = 64; // D3D10's 64 stream output entries of up to four components, GL 3.0's 64 interleaved
    // D3D10: 1024 vertices and 1024 scalars of GS output, 16 input registers (32 with SM4.1) and 32 output ones
    c.max_gs_vertices = 1024, c.max_gs_vec4s = 256, c.max_gs_inputs = sm41 ? 32u : 16u, c.max_gs_outputs = 32;
}

} // namespace

uint32_t co_take(SvgaDev& d, uint32_t type) {
    Gb& g = d.gb;
    IdPool& pool = px(d).ids[type];
    if (!pool.limit && g.cotable[type].id == kInvalidId && !cotable_grow(d, type, kPage)) return kInvalidId;
    pool.limit = g.cotable[type].data.bytes / kCoEntryBytes[type];
    uint32_t id = pool.take();
    if (id != kInvalidId) return id;
    if (!cotable_grow(d, type, g.cotable[type].data.bytes * 2u)) return kInvalidId;
    pool.limit = g.cotable[type].data.bytes / kCoEntryBytes[type];
    return pool.take();
}

void co_give(SvgaDev& d, uint32_t type, uint32_t id) {
    if (d.gb.px && id != kInvalidId) px(d).ids[type].give(id);
}

void pipe_hooks(FbDev& b) {
    SvgaDev& d = dev(&b);
    if (!d.gb.ready || d.gb.px) return;
    Px* p = usr::make<Px>();
    if (!p) return;
    d.gb.px = p;
    const gpu::Vec<uint32_t>& dc = d.gb.devcaps;
    p->sm41 = dc.size() > kDevCapSm41 && dc[kDevCapSm41];
    p->sm5 = dc.size() > kDevCapSm5 && dc[kDevCapSm5];
    // Multisampled surfaces need DEFINE_GB_SURFACE_V3 (CAP2_DX2) and SM4.1; 8x SM5 as well, as in Mesa's svga_screen.c:909-920
    if (p->sm41 && (d.gb.cap2 & kCap2Dx2) && dc.size() > kDevCapMultisample8x) {
        p->ms_counts |= (dc[kDevCapMultisample2x] ? 2u : 0u) | (dc[kDevCapMultisample4x] ? 4u : 0u);
        if ((d.gb.cap2 & kCap2Dx3) && dc[kDevCapSm5] && dc[kDevCapMultisample8x]) p->ms_counts |= 8u;
    }
    p->hw_stipple = dc.size() > kDevCapLineStipple && dc[kDevCapLineStipple];
    if (dc.size() > kDevCapMaxAaLineWidth) {
        const float w = __builtin_bit_cast(float, dc[kDevCapMaxLineWidth]), aw = __builtin_bit_cast(float, dc[kDevCapMaxAaLineWidth]);
        p->hw_line_width = w > 1.0f ? w : 1.0f, p->hw_aa_line_width = aw > 1.0f ? aw : 1.0f;
    }
    p->ring = bo_take(d, kRingBytes);
    p->ring_cb = p->ring ? res_get(d, *p->ring, buffer_desc(kRingBytes, kSurfBindConstantBuffer)) : nullptr;
    p->ring_vb = p->ring ? res_get(d, *p->ring, buffer_desc(kRingBytes, kBufFlags)) : nullptr;
    if (!p->ring_cb || !p->ring_vb) return pipe_fini(d);
    mem_hooks(b);
    display_hooks(b);
    b.pipe_caps = caps, b.pipe_fmt_caps = fmt_caps;
    b.pipe_shader_create = shader_create, b.pipe_shader_destroy = shader_destroy;
    b.pipe_draw = draw, b.pipe_draw_supported = draw_supported, b.pipe_clear = clear;
    if (p->sm5) b.pipe_dispatch = dispatch, b.pipe_dispatch_supported = dispatch_supported;
    b.pipe_write = write, b.pipe_copy = copy, b.pipe_blit = blit, b.pipe_blit_region = blit_region;
    b.pipe_tex_size = tex_size, b.pipe_tex_align = tex_align, b.pipe_zs_size = zs_size, b.pipe_zs_align = zs_align;
    b.pipe_tex_write = tex_write, b.pipe_tex_read = tex_read;
    b.hw_sync_read = sync_read;
    query_hooks(b);
    b.pipe_native_only = true, b.pipe_2d_pitch = 0;
}

// Views of a surface that goes away; cached ones would name a new surface of the same id later
void pipe_drop_sid(SvgaDev& d, uint32_t sid) {
    if (!d.gb.px) return;
    Px& p = px(d);
    // Views of the surface go; the context forgets them and the buffers bound from it first (as vmwgfx scrubs bindings)
    bool views = false;
    for (const Obj* b : p.buckets)
        for (const Obj* o = b; o; o = o->next) views |= o->sid == sid;
    if (views) {
        uint32_t none[2 + kSm4Units];
        for (uint32_t& v : none) v = kInvalidId;
        none[0] = 0;
        (void)put3dv(d, true, kCmdDxSetRenderTargets, none + 1, 1);
        for (uint32_t type = kShaderVs; type <= kShaderGs; ++type)
            none[1] = type, (void)put3dv(d, true, kCmdDxSetShaderResources, none, 2 + kSm4Units);
        if (p.sm5) {
            none[1] = kShaderCs, (void)put3dv(d, true, kCmdDxSetShaderResources, none, 2 + kSm4Units);
            uint32_t nuav[1 + kSm5Uavs];
            nuav[0] = 0;
            for (uint32_t u = 0; u < kSm5Uavs; ++u) nuav[1 + u] = p.bound_uav[u] = kInvalidId;
            (void)put3dv(d, true, kCmdDxSetCsUaViews, nuav, 1 + kSm5Uavs);
        }
        none[1] = kInvalidId;
    }
    for (uint32_t t = 0; t < Px::kShaderSlots; ++t)
        for (uint32_t k = 0; k < kSm4Units; ++k)
            if (p.cb_sid[t][k] == sid) (void)set_cb(d, k, kShaderVs + t, kInvalidId, 0, 0);
    for (uint32_t k = 0; k <= P::kMaxVertexBuffers; ++k)
        if (p.vb_sid[k] == sid) {
            p.vb_sid[k] = kInvalidId;
            (void)put3d(d, true, kCmdDxSetVertexBuffers, k, kInvalidId, 0u, 0u);
        }
    if (p.ib_sid == sid) p.ib_sid = kInvalidId, (void)put3d(d, true, kCmdDxSetIndexBuffer, kInvalidId, 77u, 0u);
    for (Obj* b : p.buckets)
        for (Obj *o = b, *nx; o; o = nx)
            if (nx = o->next, o->sid == sid) obj_destroy(d, o);
}

void pipe_fini(SvgaDev& d) {
    Px* p = d.gb.px;
    if (!p) return;
    query_fini(d);
    P::Shader* own[27] = {p->clear_vs, p->clear_fs, p->blit_vs};
    for (uint32_t k = 0; k < 12; ++k) own[3 + k] = p->blit_fs[k / 3][k % 3], own[15 + k] = p->resolve_fs[k / 4][k % 4];
    for (P::Shader* sh : own)
        if (sh) {
            Shader* x = reinterpret_cast<Shader*>(sh);
            for (Variant* v : x->vars) variant_free(d, v);
            usr::destroy(x);
        }
    for (Expand* e : p->expands) expand_free(d, e);
    for (SysBo* bo : p->scan_bo) bo_give(d, bo);
    for (Obj* b : p->buckets)
        for (Obj *o = b, *nx; o; o = nx) nx = o->next, obj_destroy(d, o);
    SysBo* ring = p->ring;
    d.gb.px = nullptr;
    if (ring) bo_give(d, ring);
    usr::destroy(p);
}

} // namespace fb::svga
