// Software execution of the programmable pipeline: vertex, tessellation, geometry, assembly, clipping
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/util/sw_pipe_priv.h"
#include "core/util/sw_pipe_rast_jit.h"

namespace gpu::sw::detail {

// ---------------------------------------------------------------------------------------------
// Vertex processing

float Ctx::dist(const Vtx* v, uint32_t p) const {
    const float x = v->clip[0], y = v->clip[1], z = v->clip[2], w = v->clip[3];
    const View& a = views[v->view];
    switch (p) {
    case 0: return x - a.gxlo * w;
    case 1: return a.gxhi * w - x;
    case 2: return y - a.gylo * w;
    case 3: return a.gyhi * w - y;
    case 4: return half_z ? z : z + w;
    case 5: return w - z;
    case 6: return w - kWMin;
    default: return attr(v)[cd_off + p - kPlaneUser];
    }
}

uint64_t Ctx::outcode(const Vtx* v) const {
    for (int c = 0; c < 4; ++c)
        if (!fm::isfinite(v->clip[c])) return kCodeKilled;
    uint64_t code = 0;
    for (uint32_t p = 0; p < kPlaneUser + ncd; ++p)
        if ((plane_mask >> p & 1) && !(dist(v, p) >= 0.0f)) code |= 1ull << p;
    return code;
}

void Ctx::to_window(Vtx* v) const {
    const float iw = 1.0f / v->clip[3];
    const View& a = views[v->view];
    v->win[0] = fm::clamp(a.cx - msx + v->clip[0] * iw * a.sx, -kCoordClamp, kCoordClamp);
    v->win[1] = fm::clamp(a.cy - msy + v->clip[1] * iw * a.sy, -kCoordClamp, kCoordClamp);
    v->win[2] = a.cz + v->clip[2] * iw * a.sz;
    v->win[3] = iw;
}

void Ctx::shade(const int32_t* slots, const uint32_t* vids, uint32_t n) {
    const pipe::EdgeFlags& ef = st->edge;
    for (uint32_t l = 0; l < n; ++l) {
        uint32_t e = 1;
        if (ef.on) {
            const uint64_t off = uint64_t{vids[l]} * ef.stride;
            e = ef.mem.vram < vram_size && off < ef.mem.size && off < vram_size - ef.mem.vram ? *mem_at(vram, ef.mem.vram + off) != 0 : 1;
        }
        vtx(slots[l])->edge = e;
    }
    for (const VsIn& in : vins) {
        ip::Reg* const r = vm.in(in.reg);
        if (in.kind == kInFetch && !in.divisor && in.base) {
            if (jit_rop::VFetchFn vfn = jit_rop::lookup_vfetch(in.fmt)) {
                jit_rop::VFetchArgs va{in.base, in.size, vids, in.offset, in.stride, n, r};
                vfn(&va);
                continue;
            }
        }
        for (uint32_t l = 0; l < n; ++l) {
            uint32_t v[4];
            switch (in.kind) {
            case kInFetch: {
                const uint32_t elem = in.divisor ? draw.base_instance + instance / in.divisor : vids[l];
                const uint64_t off = in.offset + uint64_t{elem} * in.stride, bytes = pipe::fmt_info(in.fmt).bytes;
                fetch_attr(in.fmt, in.base && off <= in.size && bytes <= in.size - off ? in.base + off : nullptr, v);
                break;
            }
            case kInVertexId: v[0] = v[1] = v[2] = v[3] = vids[l]; break;
            case kInInstanceId: v[0] = v[1] = v[2] = v[3] = instance; break;
            default: v[0] = in.value[0], v[1] = in.value[1], v[2] = in.value[2], v[3] = in.value[3]; break;
            }
            for (int c = 0; c < 4; ++c) r[l / ip::kLanes].v[c][l % ip::kLanes] = v[c];
        }
    }
    const uint32_t alive = vm.run((1u << n) - 1, false);
    for (uint32_t l = 0; l < n; ++l) {
        Vtx* v = vtx(slots[l]);
        if (tep || gsp) hand_over(vm, tep ? tins : gins, l, v, alive >> l & 1);
        else store_vertex(vm, l, v, alive >> l & 1);
    }
}

// The outputs of lane l that the next shader takes, in the order of its inputs
void Ctx::hand_over(ip::Machine& m, const Vec<uint32_t>& regs, uint32_t l, Vtx* v, bool alive) {
    v->code = alive ? 0 : kCodeKilled;
    uint32_t* at = reinterpret_cast<uint32_t*>(attr(v));
    for (uint32_t r : regs)
        for (uint32_t c = 0; c < 4; ++c) *at++ = r == kNone ? 0u : m.out(r, l / ip::kLanes)->v[c][l % ip::kLanes];
}

// The outputs of a lane as a vertex for clipping, rasterization and capture
void Ctx::store_vertex(ip::Machine& m, uint32_t lane, Vtx* v, bool alive) {
    const uint32_t g = lane / ip::kLanes, l = lane % ip::kLanes;
    float* at = attr(v);
    for (uint32_t k = 0; k < ncd + ncull; ++k) at[cd_off + k] = 0.0f;
    v->clip[0] = v->clip[1] = v->clip[2] = v->clip[3] = 0.0f;
    v->psize = point_size, v->layer = v->view = 0;
    for (const VsOut& o : vouts) {
        const ip::Reg& r = *m.out(o.reg, g);
        if (o.kind == kOutPos) {
            for (int c = 0; c < 4; ++c) v->clip[c] = f(r.v[c][l]);
        } else if (o.kind == kOutPsize) {
            v->psize = fm::clamp(f(r.v[0][l]), 1.0f, kMaxWide);
        } else if (o.kind == kOutLayer) {
            v->layer = r.v[0][l];
        } else if (o.kind == kOutView) {
            v->view = view_of(r.v[0][l]);
        } else {
            for (int c = 0; c < 4; ++c)
                if (o.dst[c] != kNone) __builtin_memcpy(at + o.dst[c], &r.v[c][l], 4); // raw bits: flat integers
        }
    }
    uint32_t w = cap_off;
    for (const Capture& c : caps)
        for (uint32_t k = 0; k < c.d.count; ++k, ++w) {
            const uint32_t bits = c.reg == kNone ? 0u : m.out(c.reg, g)->v[c.d.first + k][l];
            __builtin_memcpy(at + w, &bits, 4);
        }
    v->code = alive ? outcode(v) : kCodeKilled;
    if (!(v->code & (kCodeKilled | 1ull << kPlaneW))) to_window(v);
}

// ---------------------------------------------------------------------------------------------
// Tessellation, one patch at a time

// Runs the control shader on the open patch, four invocations together, those of a patch up to each barrier in turn
bool Ctx::control() {
    const ip::Info& ci = ip::info(tcp);
    const uint32_t nv = st->patch_vertices;
    for (uint32_t& w : pmem) w = 0;
    for (uint32_t i = 0; i < ci.inputs; ++i) {
        const Sem sem = ip::input(tcp, i).sem;
        for (uint32_t k = 0; k < (shader::prim_input(sem) ? 1 : nv); ++k) {
            const uint32_t* at = reinterpret_cast<const uint32_t*>(attr(vtx(patch[k]))) + 4 * i;
            for (uint32_t c = 0; c < 4; ++c)
                for (uint32_t l = 0; l < ip::kLanes; ++l)
                    tcm.in(i, k)->v[c][l] = sem == Sem::kPrimitiveId ? prim_id : sem == Sem::kPatchVertices ? nv : at[c];
        }
    }
    const uint32_t groups = (ci.patch_vertices + ip::kLanes - 1) / ip::kLanes;
    auto enter = [&](uint32_t g) {
        uint32_t id[ip::kLanes], lanes = 0;
        for (uint32_t l = 0; l < ip::kLanes; ++l) id[l] = g * ip::kLanes + l, lanes |= uint32_t{id[l] < ci.patch_vertices} << l;
        tcm.set_patch(pmem.data(), id, ip::kLanes);
        for (uint32_t i = 0; i < ci.inputs; ++i)
            if (ip::input(tcp, i).sem == Sem::kInvocationId)
                for (uint32_t l = 0; l < ip::kLanes; ++l) tcm.in(i)->v[0][l] = id[l];
        return lanes;
    };
    if (!ci.barrier || groups == 1) {
        for (uint32_t g = 0; g < groups; ++g) tcm.run(enter(g), false);
        return true;
    }
    while (tctx.size() < groups) {
        ip::Machine::Context* c = gpu::make<ip::Machine::Context>();
        if (!c || !tctx.push(c)) return gpu::destroy(c), false;
    }
    for (uint32_t g = 0; g < groups; ++g) {
        tcm.start(enter(g), false, true);
        if (!tcm.fork(*tctx[g])) return false;
    }
    for (bool more = true; more;) {
        more = false;
        for (uint32_t g = 0; g < groups; ++g) {
            tcm.swap(*tctx[g]);
            (void)enter(g);
            more |= !tcm.resume();
            tcm.swap(*tctx[g]);
        }
    }
    return true;
}

void Ctx::patch_prims() {
    for (uint32_t k = 0; k < st->patch_vertices; ++k)
        if (vtx(patch[k])->code & kCodeKilled) return;
    stat(abi::PipeQueryType::kTcsPatches);
    if (!control()) return;
    const ip::Info &ci = ip::info(tcp), &ei = ip::info(tep);
    float outer[4] = {}, inner[2] = {};
    const uint32_t oo = ip::find_output(tcp, Sem::kTessOuter, 0), oi = ip::find_output(tcp, Sem::kTessInner, 0);
    for (uint32_t c = 0; c < 4 && oo != kNone; ++c) outer[c] = f(pmem[ip::patch_word(ci, 0, oo, c)]);
    for (uint32_t c = 0; c < 2 && oi != kNone; ++c) inner[c] = f(pmem[ip::patch_word(ci, 0, oi, c)]);
    if (!tess::tessellate(ei.domain, ei.spacing, ei.ccw, ei.point_mode, outer, inner, tess) || tess.points.empty()) return;
    const uint32_t n = static_cast<uint32_t>(tess.points.size()), ni = static_cast<uint32_t>(tess.index.size());
    stat(abi::PipeQueryType::kTesInvocations, n);
    if (const size_t words = (size_t{kTessBase} + n) * vstride; words > vbuf.size() && !vbuf.resize(words)) return;

    for (const Link& k : tlink)
        for (uint32_t v = 0; v < (k.patch ? 1 : ei.vertices); ++v)
            for (uint32_t c = 0; c < 4; ++c) {
                const uint32_t w = k.out == kNone || v >= ci.patch_vertices ? 0 : pmem[ip::patch_word(ci, v, k.out, c)];
                for (uint32_t l = 0; l < ip::kLanes; ++l) tem.in(k.in, v)->v[c][l] = w;
            }
    uint32_t coord = kNone;
    for (uint32_t i = 0; i < ei.inputs; ++i) {
        const Sem sem = ip::input(tep, i).sem;
        if (sem == Sem::kTessCoord) coord = i;
        if (sem == Sem::kPrimitiveId || sem == Sem::kPatchVertices)
            for (uint32_t& w : tem.in(i)->v[0]) w = sem == Sem::kPrimitiveId ? prim_id : ci.patch_vertices;
    }
    for (uint32_t i = 0; i < n; i += ip::kLanes) {
        const uint32_t m = n - i < ip::kLanes ? n - i : ip::kLanes;
        for (uint32_t l = 0; l < m && coord != kNone; ++l) {
            const tess::Point& p = tess.points[i + l];
            ip::Reg& r = *tem.in(coord);
            r.v[0][l] = u(p.u), r.v[1][l] = u(p.v);
            r.v[2][l] = u(ei.domain == shader::Domain::kTriangles ? 1.0f - p.u - p.v : 0.0f);
        }
        const uint32_t alive = tem.run((1u << m) - 1, false);
        for (uint32_t l = 0; l < m; ++l) {
            Vtx* v = vtx(static_cast<int32_t>(kTessBase + i + l));
            v->edge = 1;
            if (gsp) hand_over(tem, gins, l, v, alive >> l & 1);
            else store_vertex(tem, l, v, alive >> l & 1);
        }
    }
    auto slot = [&](uint32_t i) { return static_cast<int32_t>(kTessBase + tess.index[i]); };
    for (uint32_t i = 0; i < ni;) {
        stip = 0;
        if (ei.point_mode) point_prim(slot(i)), ++i;
        else if (ei.domain == shader::Domain::kIsolines) line_prim(slot(i), slot(i + 1)), i += 2;
        else tri(slot(i), slot(i + 1), slot(i + 2)), i += 3;
    }
}

// ---------------------------------------------------------------------------------------------
// Geometry shader, one input primitive at a time

void Ctx::geometry(const int32_t* slots, uint32_t n) {
    const uint32_t nin = ip::info(gsp).inputs, nv = ip::info(gsp).vertices;
    if (n != nv) return;
    for (uint32_t k = 0; k < n; ++k) {
        const Vtx* v = vtx(slots[k]);
        if (v->code & kCodeKilled) return;
        const uint32_t* at = reinterpret_cast<const uint32_t*>(attr(v));
        for (uint32_t i = 0; i < nin; ++i)
            for (uint32_t c = 0; c < 4; ++c) gm.in(i, k)->v[c][0] = i == gprim_in ? prim_id : at[4 * i + c];
    }
    in_gs = true;
    stat(abi::PipeQueryType::kGsInvocations, ip::info(gsp).gs_invocations);
    for (uint32_t i = 0; i < ip::info(gsp).gs_invocations; ++i) {
        if (ginv_in != kNone) gm.in(ginv_in, 0)->v[0][0] = i;
        gcount = gn = 0;
        gm.run(1, false);
    }
    in_gs = false;
}

void Ctx::emit(bool end, uint32_t stream) {
    if (end) {
        gn = 0;
        return;
    }
    const ip::Info& gi = ip::info(gsp);
    if (gcount >= gi.gs_max_vertices) return;
    ++gcount;
    const int32_t s = static_cast<int32_t>(kGsBase + gnext);
    gnext = (gnext + 1) % kGsRing;
    store_vertex(gm, 0, vtx(s), true);
    vtx(s)->edge = 1;
    if (stream) return void(capture(&s, 1, stream)); // points that are not rasterized
    if (!gn) stip = 0;
    if (gi.gs_out == shader::GsPrim::kPoints || gn >= (gi.gs_out == shader::GsPrim::kLines ? 1u : 2u)) stat(abi::PipeQueryType::kGsPrims);
    if (gi.gs_out == shader::GsPrim::kPoints) point_prim(s);
    else if (gi.gs_out == shader::GsPrim::kLines) gn ? line_prim(gb, s) : void();
    else if (gn >= 2) !(gn & 1) ? tri(ga, gb, s) : flat_first ? tri(ga, s, gb) : tri(gb, ga, s);
    ga = gb, gb = s;
    ++gn;
}

// Selects the layer the following primitive is drawn to; false if the targets have no such layer
bool Ctx::to_layer(uint32_t l) {
    if (l == cur_layer) return true;
    if (l >= layers) return layers == 1;
    cur_layer = l;
    for (uint32_t i = 0; i < nrt; ++i) rt[i].base = rt[i].base0 + l * rt[i].layer_stride;
    if (ds_on) {
        ds.z.base = ds.z.base0 + l * ds.z.layer_stride;
        if (ds.separate.base0) ds.separate.base = ds.separate.base0 + l * ds.separate.layer_stride;
    }
    return true;
}

// Layer and viewport of a primitive are those of its provoking vertex: the others move there, as copies
bool Ctx::select(const Vtx* prov, Vtx** v, uint32_t n) {
    scratch_used = 0, cur_view = prov->view;
    for (uint32_t i = 0; i < n; ++i) {
        if (v[i]->view == cur_view || (v[i]->code & kCodeKilled)) continue;
        Vtx* c = new_vtx();
        if (!c) return false;
        __builtin_memcpy(c, v[i], size_t(vstride) * 4);
        c->view = cur_view, c->code = outcode(c);
        if (!(c->code & (kCodeKilled | 1ull << kPlaneW))) to_window(c);
        v[i] = c;
    }
    return views[cur_view].on && to_layer(prov->layer);
}

// ---------------------------------------------------------------------------------------------
// Primitive assembly across vertex batches

void Ctx::restart() {
    if (draw.prim == PipePrim::kLineLoop && an >= 2) line_prim(ab, af), prim_done();
    if (draw.prim == PipePrim::kPolygon && an >= 3) prim_done();
    if (draw.prim == PipePrim::kTriangleStripAdj && an >= 6) strip_adj(an / 2 - 3, true);
    an = 0, aa = ab = af = -1, stip = 0;
}

// Triangle i of a strip with adjacency (GL 3.2 table 2.4); hist ends with vertex an, counted from 1 as there
void Ctx::strip_adj(uint32_t i, bool last) {
    const uint32_t b = 2 * i, lo = an - kHistory; // hist[0] is vertex lo + 1
    auto v = [&](uint32_t k) { return hist[k - lo - 1]; };
    int32_t s[6] = {v(b + 1), 0, v(b + 3), 0, v(b + 5), 0};
    const int32_t before = i ? v(b - 1) : v(2), side = v(b + 4), after = v(last ? b + 6 : b + 7);
    if (!(i & 1)) s[1] = before, s[3] = after, s[5] = side;
    else s[0] = v(b + 3), s[2] = v(b + 1), s[1] = before, s[3] = side, s[5] = after;
    if (gsp) geometry(s, 6);
    else (i & 1) && flat_first ? tri(s[2], s[4], s[0]) : tri(s[0], s[2], s[4]);
    prim_done();
}

void Ctx::put_adj(int32_t s) {
    for (uint32_t k = 0; k + 1 < kHistory; ++k) hist[k] = hist[k + 1];
    hist[kHistory - 1] = s;
    ++an;
    const int32_t *l4 = hist + kHistory - 4, *l6 = hist + kHistory - 6;
    switch (draw.prim) {
    case PipePrim::kLinesAdj:
    case PipePrim::kLineStripAdj:
        if (draw.prim == PipePrim::kLinesAdj ? an % 4 != 0 : an < 4) return;
        if (draw.prim == PipePrim::kLinesAdj) stip = 0;
        if (gsp) geometry(l4, 4);
        else line_prim(l4[1], l4[2]);
        break;
    case PipePrim::kTrianglesAdj:
        if (an % 6) return;
        if (gsp) geometry(l6, 6);
        else tri(l6[0], l6[2], l6[4]);
        break;
    default:
        if (an >= 8 && !(an & 1)) strip_adj((an - 8) / 2, false);
        return;
    }
    prim_done();
}

// last: s ends the primitive (draw end or restart next), closing a polygon
void Ctx::put(int32_t s, bool last) {
    bool done = false;
    switch (draw.prim) {
    case PipePrim::kPoints: point_prim(s), done = true; break;
    case PipePrim::kLines:
        if ((done = an & 1)) stip = 0, line_prim(ab, s);
        break;
    case PipePrim::kLineStrip:
        if ((done = an)) line_prim(ab, s);
        break;
    case PipePrim::kLineLoop:
        if (!an) af = s;
        else line_prim(ab, s), done = true;
        break;
    case PipePrim::kTriangles:
        if (an % 3 == 0) aa = s;
        else if (an % 3 == 2) tri(aa, ab, s, edge_bits(aa, ab, s, 7)), done = true;
        break;
    case PipePrim::kTriangleStrip:
        if ((done = an >= 2)) {
            if (!((an - 2) & 1)) tri(aa, ab, s);
            else if (flat_first) tri(aa, s, ab);
            else tri(ab, aa, s);
        }
        aa = ab;
        break;
    case PipePrim::kTriangleFan:
        if (!an) af = s;
        else if ((done = an >= 2)) flat_first ? tri(ab, s, af) : tri(af, ab, s);
        break;
    // Split along the diagonal to the last vertex; the diagonal is no boundary edge
    case PipePrim::kQuads:
        if (an % 4 == 0) af = s;
        else if (an % 4 == 1) aa = s;
        else if ((done = an % 4 == 3)) tri(af, aa, s, edge_bits(af, aa, s, 5)), tri(aa, ab, s, edge_bits(aa, ab, s, 3));
        break;
    case PipePrim::kQuadStrip:
        if ((done = an >= 3 && (an & 1))) tri(af, aa, s, 3), tri(ab, af, s, 5);
        af = aa, aa = ab;
        break;
    case PipePrim::kPolygon:
        if (!an) af = s;
        else if (an >= 2) tri(af, ab, s, edge_bits(af, ab, s, (an == 2 ? 1 : 0) | 2 | (last ? 4 : 0)), vtx(af));
        break;
    case PipePrim::kPatches:
        patch[an % st->patch_vertices] = s;
        if ((done = (an + 1) % st->patch_vertices == 0)) patch_prims();
        break;
    default: return put_adj(s);
    }
    if (done) prim_done();
    ab = s;
    ++an;
}

// Moves vertices still referenced by the assembler into the carry slots of the next batch.
void Ctx::carry() {
    int32_t* refs[kCarry] = {&af, &aa, &ab};
    for (uint32_t k = 0; k < kHistory; ++k) refs[3 + k] = &hist[k];
    for (uint32_t k = 0; k < shader::kMaxPatchVertices; ++k) refs[3 + kHistory + k] = &patch[k];
    const int32_t stage = kCarry + kBatch;
    for (int32_t i = 0; i < int32_t{kCarry}; ++i)
        if (*refs[i] >= 0) __builtin_memcpy(vtx(stage + i), vtx(*refs[i]), size_t(vstride) * 4);
    for (int32_t i = 0; i < int32_t{kCarry}; ++i)
        if (*refs[i] >= 0) {
            __builtin_memcpy(vtx(i), vtx(stage + i), size_t(vstride) * 4);
            *refs[i] = i;
        }
}

void Ctx::run() {
    const pipe::IndexBuffer& ib = st->ib;
    const uint32_t ibytes = ib.index_bytes;
    const bool indexed = draw.indexed && (ibytes == 1 || ibytes == 2 || ibytes == 4);
    if (draw.indexed && !indexed) return;
    const uint8_t* ip = nullptr;
    uint64_t isize = 0;
    if (indexed && ib.mem.vram < vram_size) {
        ip = mem_at(vram, ib.mem.vram);
        isize = ib.mem.size < vram_size - ib.mem.vram ? ib.mem.size : vram_size - ib.mem.vram;
    }
    const uint32_t imask = ibytes == 4 ? 0xffffffffu : (1u << (8 * ibytes)) - 1;
    const uint32_t restart_idx = ib.restart_index & imask;
    for (instance = 0; instance < draw.instances; ++instance) {
        an = 0, aa = ab = af = -1, prim_id = 0;
        for (int32_t& h : hist) h = -1;
        for (int32_t& h : patch) h = -1;
        for (uint32_t pos = 0; pos < draw.count;) {
            carry();
            const uint32_t nb = draw.count - pos < kBatch ? draw.count - pos : kBatch;
            ++gen;
            int32_t next = kCarry, pslot[ip::kRunLanes];
            uint32_t pvid[ip::kRunLanes], np = 0;
            for (uint32_t e = 0; e < nb; ++e) {
                uint32_t vid;
                if (indexed) {
                    const uint64_t off = (uint64_t{draw.first} + pos + e) * ibytes;
                    uint32_t raw = 0;
                    if (ip && off + ibytes <= isize) raw = ibytes == 1 ? ip[off] : ibytes == 2 ? ld16(ip + off) : ld32(ip + off);
                    if (ib.restart && raw == restart_idx) {
                        eslot[e] = -1;
                        continue;
                    }
                    vid = raw + static_cast<uint32_t>(draw.base_vertex);
                    HashEnt* h = hash.data();
                    uint32_t k = (vid * 0x9e3779b1u) >> (32 - kHashBits);
                    while (h[k].gen == gen && h[k].key != vid) k = (k + 1) & ((1u << kHashBits) - 1);
                    if (h[k].gen == gen) {
                        eslot[e] = static_cast<int32_t>(h[k].slot);
                        continue;
                    }
                    h[k] = {vid, static_cast<uint32_t>(next), gen};
                } else {
                    vid = draw.first + pos + e;
                }
                stat(abi::PipeQueryType::kVsInvocations);
                eslot[e] = next;
                pslot[np] = next++, pvid[np] = vid;
                if (++np == ip::kRunLanes) shade(pslot, pvid, np), np = 0;
            }
            if (np) shade(pslot, pvid, np);
            for (uint32_t e = 0; e < nb; ++e) {
                if (eslot[e] < 0) {
                    restart();
                    continue;
                }
                stat(abi::PipeQueryType::kIaVertices);
                bool last = pos + e + 1 == draw.count;
                if (!last && e + 1 < nb) {
                    last = eslot[e + 1] < 0;
                } else if (!last && indexed && ib.restart) {
                    const uint64_t off = (uint64_t{draw.first} + pos + e + 1) * ibytes;
                    if (ip && off + ibytes <= isize)
                        last = (ibytes == 1 ? ip[off] : ibytes == 2 ? ld16(ip + off) : ld32(ip + off)) == restart_idx;
                }
                put(eslot[e], last);
            }
            pos += nb;
        }
        restart();
    }
}

// ---------------------------------------------------------------------------------------------
// Clipping

Vtx* Ctx::new_vtx() {
    if (scratch_used >= scratch_cap) return nullptr;
    return reinterpret_cast<Vtx*>(scratch.data() + size_t(scratch_used++) * vstride);
}

// Point on segment a (inside) -> b at clip-space parameter t; noperspective attributes use the
// matching screen-space parameter.
Vtx* Ctx::lerp_vtx(const Vtx* a, const Vtx* b, float t) {
    Vtx* n = new_vtx();
    if (!n) return nullptr;
    for (int c = 0; c < 4; ++c) n->clip[c] = a->clip[c] + (b->clip[c] - a->clip[c]) * t;
    const float* aa_ = attr(a);
    const float* ba = attr(b);
    float* na = attr(n);
    for (uint32_t k = 0; k < n_lin; ++k) na[k] = aa_[k] + (ba[k] - aa_[k]) * t;
    if (n_np > n_lin) {
        const float wd = (1.0f - t) * a->clip[3] + t * b->clip[3];
        const float us = wd != 0.0f ? t * b->clip[3] / wd : t;
        for (uint32_t k = n_lin; k < n_np; ++k) na[k] = aa_[k] + (ba[k] - aa_[k]) * us;
    }
    __builtin_memcpy(na + n_np, aa_ + n_np, size_t(n_flat - n_np) * 4);
    for (uint32_t k = cd_off; k < nattr; ++k) na[k] = aa_[k] + (ba[k] - aa_[k]) * t;
    n->psize = a->psize, n->code = 0, n->view = a->view;
    return n;
}

// edges: bit k set if the edge from vertex k to the next is a polygon boundary edge
// Writes the vertices of a primitive to the stream buffers if it fits in all of them; false without rasterization
bool Ctx::capture(const int32_t* slots, uint32_t n, uint32_t stream) {
    const pipe::StreamOut& so = st->so;
    auto* count = prims ? &prims->stream[stream] : nullptr;
    uint32_t& at = so_verts[stream];
    bool &full = so_full[stream], any = false;
    if (count) ++count->generated;
    for (uint32_t b = 0; b < so.nbuf; ++b) {
        if (so.buf[b].stream != stream) continue;
        any = true;
        full |= so.buf[b].mem.vram >= vram_size || so.buf[b].mem.size > vram_size - so.buf[b].mem.vram ||
                (uint64_t{at} + n) * so.buf[b].stride > so.buf[b].mem.size;
    }
    if (!any || full) return raster_on;
    if (count) ++count->written, count->vertices += n;
    for (uint32_t i = 0; i < n; ++i, ++at) {
        const float* src = attr(vtx(slots[i])) + cap_off;
        for (const Capture& c : caps) {
            const pipe::StreamBuffer& b = so.buf[c.d.buffer];
            if (b.stream == stream) __builtin_memcpy(mem_at(vram, b.mem.vram) + uint64_t{at} * b.stride + c.d.offset, src, c.d.count * 4u);
            src += c.d.count;
        }
    }
    return raster_on;
}

// Dropped by a cull distance negative or NaN at all its vertices
bool Ctx::culled(Vtx* const* v, uint32_t n) const {
    for (uint32_t k = 0; k < ncull; ++k) {
        bool all = true;
        for (uint32_t i = 0; i < n && all; ++i) all = !(attr(v[i])[cd_off + ncd + k] >= 0.0f);
        if (all) return true;
    }
    return false;
}

void Ctx::emit_geom(PipePrim prim, Vtx* const* v, uint32_t n) {
    if (batch_failed) return;
    const uint32_t stride = 4u + 4u * geom->nparams;
    const uint32_t cur_v = static_cast<uint32_t>(geom->verts.size() / stride);
    if (cur_v + n > geom->max_verts) { batch_failed = true; return; }
    const float size = prim == PipePrim::kPoints ? v[0]->psize : 0.0f;
    if (geom->spans.empty() || geom->spans.back().prim != prim || geom->spans.back().point_size != size ||
        geom->spans.back().layer != cur_layer || geom->spans.back().view != cur_view) {
        if (!geom->spans.push({prim, cur_layer, cur_view, cur_v, 0, size})) { batch_failed = true; return; }
    }
    for (uint32_t k = 0; k < n; ++k) {
        for (uint32_t c = 0; c < 4; ++c)
            if (!geom->verts.push(v[k]->clip[c])) { batch_failed = true; return; }
        const float* a = attr(v[k]);
        for (uint32_t p = 0; p < geom->nparams; ++p) {
            const uint32_t off = geom_off[p];
            for (uint32_t c = 0; c < 4; ++c) {
                const float val = off != kNone ? a[off + c] : (c == 3 ? 1.0f : 0.0f);
                if (!geom->verts.push(val)) { batch_failed = true; return; }
            }
        }
    }
    geom->spans.back().count += n;
}

void Ctx::tri(int32_t i0, int32_t i1, int32_t i2, uint8_t edges, const Vtx* prov) {
    const int32_t so_slots[3] = {i0, i1, i2};
    if (gsp && !in_gs) return geometry(so_slots, 3);
    if (!capture(so_slots, 3)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v[3] = {vtx(i0), vtx(i1), vtx(i2)};
    if (!prov) prov = flat_first ? v[0] : v[2];
    if (!select(prov, v, 3) || culled(v, 3)) return;
    if (geom) {
        const uint64_t co = v[0]->code | v[1]->code | v[2]->code, ca = v[0]->code & v[1]->code & v[2]->code;
        if ((co & kCodeKilled) || (ca & ~0x7full)) return;
        if (co & ~0x7full) {
            Vtx** in = poly[0].data();
            uint32_t n = 3;
            for (uint32_t i = 0; i < 3; ++i) in[i] = v[i];
            for (uint32_t p = kPlaneUser; p < kPlaneUser + ncd && n >= 3; ++p) {
                if (!(co >> p & 1)) continue;
                Vtx** out = in == poly[0].data() ? poly[1].data() : poly[0].data();
                uint32_t m = 0;
                for (uint32_t i = 0; i < n; ++i) {
                    Vtx* a = in[i];
                    Vtx* b = in[(i + 1) % n];
                    const float da = dist(a, p), db = dist(b, p);
                    const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
                    if (ia) out[m++] = a;
                    if (ia != ib_) {
                        Vtx* x = ia ? lerp_vtx(a, b, da / (da - db)) : lerp_vtx(b, a, db / (db - da));
                        if (!x) return;
                        out[m++] = x;
                    }
                }
                in = out, n = m;
            }
            if (n < 3) return;
            for (uint32_t i = 1; i + 1 < n; ++i) {
                Vtx* tv[3] = {in[0], in[i], in[i + 1]};
                emit_geom(PipePrim::kTriangles, tv, 3);
            }
            return;
        }
        if (prov != (flat_first ? v[0] : v[2])) {
            Vtx* r[3] = {v[0], v[1], v[2]};
            if (prov == v[1]) { r[0] = v[1], r[1] = v[2], r[2] = v[0]; }
            else if (prov == v[2] && flat_first) { r[0] = v[2], r[1] = v[0], r[2] = v[1]; }
            else if (prov == v[0] && !flat_first) { r[0] = v[1], r[1] = v[2], r[2] = v[0]; }
            if (!flat_first && prov == v[1]) { r[0] = v[2], r[1] = v[0], r[2] = v[1]; }
            emit_geom(PipePrim::kTriangles, r, 3);
        } else {
            emit_geom(PipePrim::kTriangles, v, 3);
        }
        return;
    }
    const uint64_t co = v[0]->code | v[1]->code | v[2]->code, ca = v[0]->code & v[1]->code & v[2]->code;
    if ((co & kCodeKilled) || ca) return;
    // bit 0: edge to the next vertex is a boundary edge, bit 1: original vertex
    uint8_t fl[3] = {uint8_t(2 | (edges & 1)), uint8_t(2 | (edges >> 1 & 1)), uint8_t(2 | (edges >> 2 & 1))};
    if (!co) return stat(abi::PipeQueryType::kClipPrims), polygon(v, fl, 3, prov);

    // Sutherland-Hodgman; w-related planes first, each edge interpolated from its inside end.
    Vtx** in = poly[0].data();
    uint8_t* fin = pflag[0].data();
    uint32_t n = 3;
    for (uint32_t i = 0; i < 3; ++i) in[i] = v[i], fin[i] = fl[i];
    constexpr uint8_t kOrder[] = {6, 4, 5, 0, 1, 2, 3};
    for (uint32_t pi = 0; pi < 7 + ncd && n >= 3; ++pi) {
        const uint32_t p = pi < 7 ? kOrder[pi] : pi + 1;
        if (!(co >> p & 1)) continue;
        Vtx** out = in == poly[0].data() ? poly[1].data() : poly[0].data();
        uint8_t* fout = fin == pflag[0].data() ? pflag[1].data() : pflag[0].data();
        uint32_t m = 0;
        for (uint32_t i = 0; i < n; ++i) {
            Vtx* a = in[i];
            Vtx* b = in[(i + 1) % n];
            const float da = dist(a, p), db = dist(b, p);
            const bool ia = da >= 0.0f, ib_ = db >= 0.0f;
            if (ia) out[m] = a, fout[m++] = fin[i];
            if (ia != ib_) {
                Vtx* x = ia ? lerp_vtx(a, b, da / (da - db)) : lerp_vtx(b, a, db / (db - da));
                if (!x) return;
                out[m] = x, fout[m++] = ia ? 0 : (fin[i] & 1);
            }
        }
        in = out, fin = fout, n = m;
    }
    if (n < 3) return;
    for (uint32_t i = 0; i < n; ++i)
        if (!(fin[i] & 2)) to_window(in[i]);
    stat(abi::PipeQueryType::kClipPrims);
    polygon(in, fin, n, prov);
}

void Ctx::line_prim(int32_t i0, int32_t i1) {
    const int32_t so_slots[2] = {i0, i1};
    if (gsp && !in_gs) return geometry(so_slots, 2);
    if (!capture(so_slots, 2)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v[2] = {vtx(i0), vtx(i1)};
    const bool drawn = select(v[flat_first ? 0 : 1], v, 2) && !culled(v, 2);
    if (geom) {
        if (!drawn) return;
        Vtx *a = v[0], *b = v[1];
        const uint64_t co = a->code | b->code;
        if ((co & kCodeKilled) || ((a->code & b->code) & ~0x7full)) return;
        if (co & ~0x7full) {
            float t0 = 0.0f, t1 = 1.0f;
            for (uint32_t p = kPlaneUser; p < kPlaneUser + ncd; ++p) {
                if (!(co >> p & 1)) continue;
                const float da = dist(a, p), db = dist(b, p);
                if (da < 0.0f && db < 0.0f) return;
                if (da < 0.0f) t0 = fm::max(t0, da / (da - db));
                else if (db < 0.0f) t1 = fm::min(t1, da / (da - db));
            }
            if (!(t0 < t1)) return;
            Vtx* na = t0 > 0.0f ? lerp_vtx(a, b, t0) : a;
            Vtx* nb = t1 < 1.0f ? lerp_vtx(a, b, t1) : b;
            if (!na || !nb) return;
            Vtx* lv[2] = {na, nb};
            emit_geom(PipePrim::kLines, lv, 2);
            return;
        }
        emit_geom(PipePrim::kLines, v, 2);
        return;
    }
    Vtx *a = v[0], *b = v[1];
    const uint64_t co = a->code | b->code;
    if ((co & kCodeKilled) || (a->code & b->code)) return;
    const float* flat = attr(flat_first ? a : b);
    if (!drawn) return;
    if (!co) return stat(abi::PipeQueryType::kClipPrims), line(a, b, true, 0.0f, flat);
    float t0 = 0.0f, t1 = 1.0f;
    for (uint32_t p = 0; p < kPlaneUser + ncd; ++p) {
        if (!(co >> p & 1)) continue;
        const float da = dist(a, p), db = dist(b, p);
        if (da < 0.0f && db < 0.0f) return;
        if (da < 0.0f) t0 = fm::max(t0, da / (da - db));
        else if (db < 0.0f) t1 = fm::min(t1, da / (da - db));
    }
    if (!(t0 < t1)) return;
    Vtx* na = t0 > 0.0f ? lerp_vtx(a, b, t0) : a;
    Vtx* nb = t1 < 1.0f ? lerp_vtx(a, b, t1) : b;
    if (!na || !nb) return;
    if (na != a) to_window(na);
    if (nb != b) to_window(nb);
    stat(abi::PipeQueryType::kClipPrims);
    line(na, nb, true, 0.0f, flat);
}

void Ctx::point_prim(int32_t i0) {
    if (gsp && !in_gs) return geometry(&i0, 1);
    if (!capture(&i0, 1)) return;
    stat(abi::PipeQueryType::kClipInvocations);
    Vtx* v = vtx(i0);
    if (!select(v, &v, 1) || culled(&v, 1)) return;
    if (geom) {
        if (v->code & (kCodeKilled | ~0xffull)) return;
        emit_geom(PipePrim::kPoints, &v, 1);
        return;
    }
    const float x = v->clip[0], y = v->clip[1], w = v->clip[3];
    if (v->code & (kCodeKilled | 0x70 | ~0xffull)) return; // near, far, w and user planes
    if (!(x >= -w && x <= w && y >= -w && y <= w)) return;  // points are clipped by their center
    stat(abi::PipeQueryType::kClipPrims);
    point(v, true, 0.0f, attr(v));
}

// ---------------------------------------------------------------------------------------------
// Polygons, lines and points to triangles

float Ctx::poly_offset(const float* x, const float* y, const float* z, float zmax) const {
    const float ax = x[1] - x[0], ay = y[1] - y[0], bx = x[2] - x[0], by = y[2] - y[0];
    const float area = ax * by - bx * ay;
    float m = 0.0f;
    if (area != 0.0f) {
        const float dzdx = ((z[1] - z[0]) * by - (z[2] - z[0]) * ay) / area;
        const float dzdy = ((z[2] - z[0]) * ax - (z[1] - z[0]) * bx) / area;
        m = fm::max(fm::fabs(dzdx), fm::fabs(dzdy));
    }
    float r = zres;
    if (!r) { // float depth: 2^(e - 23) for the largest depth exponent of the primitive
        const int32_t e = static_cast<int32_t>((fm::bits(zmax) >> 23) & 0xff) - 23;
        r = fm::from_bits(static_cast<uint32_t>(e > 1 ? e : 1) << 23);
    }
    float o = m * st->rs.offset_factor + r * st->rs.offset_units;
    const float c = st->rs.offset_clamp;
    if (c > 0.0f) o = fm::min(o, c);
    else if (c < 0.0f) o = fm::max(o, c);
    return fm::isnan(o) ? 0.0f : o;
}

void Ctx::polygon(Vtx* const* pv, const uint8_t* fl, uint32_t n, const Vtx* prov) {
    int32_t* X = snap.data();
    int32_t* Y = X + n;
    for (uint32_t i = 0; i < n; ++i) X[i] = fm::iround(pv[i]->win[0] * kSub), Y[i] = fm::iround(pv[i]->win[1] * kSub);
    int64_t area = 0, best = 0;
    uint32_t bi = 1;
    for (uint32_t i = 1; i + 1 < n; ++i) {
        const int64_t a = int64_t{X[i] - X[0]} * (Y[i + 1] - Y[0]) - int64_t{X[i + 1] - X[0]} * (Y[i] - Y[0]);
        area += a;
        if ((a < 0 ? -a : a) > best) best = a < 0 ? -a : a, bi = i;
    }
    if (!area) return;
    const bool front = (area < 0) == front_ccw; // negative area is counter-clockwise with y down
    const abi::PipeCull cull = st->rs.cull;
    if (cull == abi::PipeCull::kFrontAndBack || (cull == abi::PipeCull::kFront && front) ||
        (cull == abi::PipeCull::kBack && !front))
        return;
    const PipePolyMode mode = front ? st->rs.poly_front : st->rs.poly_back;
    const uint32_t oflag = mode == PipePolyMode::kFill   ? abi::kPipeRsOffsetFill
                           : mode == PipePolyMode::kLine ? abi::kPipeRsOffsetLine
                                                         : abi::kPipeRsOffsetPoint;
    float offset = 0.0f;
    if (st->rs.flags & oflag) {
        const float x[3] = {pv[0]->win[0], pv[bi]->win[0], pv[bi + 1]->win[0]};
        const float y[3] = {pv[0]->win[1], pv[bi]->win[1], pv[bi + 1]->win[1]};
        const float z[3] = {pv[0]->win[2], pv[bi]->win[2], pv[bi + 1]->win[2]};
        float zmax = 0.0f;
        for (uint32_t i = 0; i < n; ++i) zmax = fm::max(zmax, fm::fabs(pv[i]->win[2]));
        offset = poly_offset(x, y, z, zmax);
    }
    const float* flat = attr(prov);
    if (mode == PipePolyMode::kFill) {
        Tri t;
        t.flat = flat, t.front = front, t.kind = kPrimTri, t.offset = offset, t.rect = &views[cur_view].tri;
        t.px = t.py = t.psize = 0.0f;
        for (uint32_t i = 1; i + 1 < n; ++i) {
            const uint32_t idx[3] = {0, i, i + 1};
            const int64_t a = int64_t{X[i] - X[0]} * (Y[i + 1] - Y[0]) - int64_t{X[i + 1] - X[0]} * (Y[i] - Y[0]);
            if (!a || (a < 0) != (area < 0)) continue; // slivers from clipping round-off
            for (int k = 0; k < 3; ++k) {
                const Vtx* v = pv[idx[k]];
                t.X[k] = X[idx[k]], t.Y[k] = Y[idx[k]], t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
            }
            if (batch) {
                if (batch_failed || batch->vertices.size() + 3 > batch->limit) {
                    batch_failed = true;
                    return;
                }
                if (fins.empty()) {
                    for (int k = 0; k < 3; ++k) {
                        const auto* v = pv[idx[k]];
                        if (!batch->vertices.push({v->win[0] - 0.5f, v->win[1] - 0.5f,
                                                   v->win[2], v->win[3],
                                                   {0.0f, 0.0f, 0.0f, 0.0f}}))
                            batch_failed = true;
                    }
                } else {
                    const auto& in = fins[batch->input];
                    auto input_value = [&](const FsIn& fi, const Vtx* v, float out[4]) {
                        if (fi.kind == kFsFragCoord) {
                            out[0] = v->win[0];
                            out[1] = fc.scale * v->win[1] + fc.offset;
                            out[2] = v->win[2];
                            out[3] = v->win[3];
                            return;
                        }
                        const float* p = (fi.kind == kFsFlat ? flat : attr(v)) +
                                         (front ? fi.off : fi.off_back);
                        out[0] = p[0], out[1] = p[1], out[2] = p[2], out[3] = p[3];
                    };
                    for (int k = 0; k < 3; ++k) {
                        const auto* v = pv[idx[k]];
                        float p4[4];
                        input_value(in, v, p4);
                        if (!batch->vertices.push({v->win[0] - 0.5f, v->win[1] - 0.5f,
                                                   v->win[2], v->win[3],
                                                   {p4[0], p4[1], p4[2], p4[3]}}))
                            batch_failed = true;
                        for (uint32_t j = 1; j < batch->ninputs; ++j) {
                            float q4[4];
                            input_value(fins[j], v, q4);
                            for (uint32_t c = 0; c < 4u; ++c)
                                if (!batch->extra.push(q4[c])) batch_failed = true;
                        }
                    }
                }
            } else raster(t);
        }
    } else if (mode == PipePolyMode::kLine) {
        stip = 0;
        for (uint32_t i = 0; i < n; ++i)
            if (fl[i] & 1) line(pv[i], pv[(i + 1) % n], front, offset, flat);
    } else {
        // Vertices starting a boundary edge (GL 2.1 section 3.5.4)
        for (uint32_t i = 0; i < n; ++i)
            if ((fl[i] & 3) == 3) point(pv[i], front, offset, flat);
    }
}

// Lines are parallelograms extended along the minor axis (GL aliased / Vulkan non-strict lines):
// one pixel per major-axis column for width 1, half-open at the end point.
void Ctx::line(const Vtx* a, const Vtx* b, bool front, float offset, const float* flat) {
    const float dx = b->win[0] - a->win[0], dy = b->win[1] - a->win[1];
    if (dx == 0.0f && dy == 0.0f) return;
    const float h = line_w * 0.5f;
    const float ox = fm::fabs(dx) >= fm::fabs(dy) ? 0.0f : h, oy = ox == 0.0f ? h : 0.0f;
    const Vtx* ends[4] = {a, b, b, a};
    const float sgn[4] = {-1.0f, -1.0f, 1.0f, 1.0f};
    int32_t X[4], Y[4];
    // Ends one sub-pixel back along the major axis: the start column is in and the end column out in every
    // direction (diamond exit at pixel centres), independent of the edge fill rule
    const int32_t bx = ox == 0.0f ? (dx > 0.0f ? 1 : -1) : 0, by = ox == 0.0f ? 0 : (dy > 0.0f ? 1 : -1);
    for (int k = 0; k < 4; ++k) {
        X[k] = fm::iround(fm::clamp(ends[k]->win[0] + sgn[k] * ox, -kCoordClamp, kCoordClamp) * kSub) - bx;
        Y[k] = fm::iround(fm::clamp(ends[k]->win[1] + sgn[k] * oy, -kCoordClamp, kCoordClamp) * kSub) - by;
    }
    Tri t;
    t.flat = flat, t.front = front, t.kind = kPrimLine, t.offset = offset, t.rect = &views[cur_view].line;
    t.px = t.py = t.psize = 0.0f;
    t.lx = a->win[0], t.ly = a->win[1], t.lcount = static_cast<uint32_t>(stip), t.ymajor = ox != 0.0f;
    if (line_aa) {
        // Antialiased: the rectangle of the line's width around the segment, grown one pixel for partial coverage
        const float len = fm::sqrt(dx * dx + dy * dy), ux = dx / len, uy = dy / len, ah = line_aw * 0.5f;
        t.aa = true, t.ux = ux, t.uy = uy, t.len = len, t.lh = ah, t.lstip = stip;
        stip += len;
        const float ex = ux, ey = uy, nx = -uy * (ah + 1.0f), ny = ux * (ah + 1.0f);
        const float cxs[4] = {a->win[0] - ex - nx, b->win[0] + ex - nx, b->win[0] + ex + nx, a->win[0] - ex + nx};
        const float cys[4] = {a->win[1] - ey - ny, b->win[1] + ey - ny, b->win[1] + ey + ny, a->win[1] - ey + ny};
        for (int k = 0; k < 4; ++k) {
            X[k] = fm::iround(fm::clamp(cxs[k], -kCoordClamp, kCoordClamp) * kSub);
            Y[k] = fm::iround(fm::clamp(cys[k], -kCoordClamp, kCoordClamp) * kSub);
        }
    } else {
        stip += static_cast<float>(fm::iround(fm::fabs(t.ymajor ? dy : dx)));
    }
    constexpr int kIdx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto& tri : kIdx) {
        for (int k = 0; k < 3; ++k) {
            const Vtx* v = ends[tri[k]];
            t.X[k] = X[tri[k]], t.Y[k] = Y[tri[k]], t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
        }
        raster(t);
    }
}

// flat: the provoking vertex's attributes for the points of an unfilled polygon (GL 3.2 section 2.19.7)
void Ctx::point(const Vtx* v, bool front, float offset, const float* flat) {
    const float s = v->psize, h = s * 0.5f + (point_aa ? 1.0f : 0.0f), x = v->win[0], y = v->win[1];
    const float cxs[4] = {x - h, x + h, x + h, x - h}, cys[4] = {y - h, y - h, y + h, y + h};
    Tri t;
    t.flat = flat ? flat : attr(v), t.front = front, t.kind = kPrimPoint, t.offset = offset, t.rect = &views[cur_view].point;
    t.px = x, t.py = y, t.psize = s, t.aa = point_aa;
    constexpr int kIdx[2][3] = {{0, 1, 2}, {0, 2, 3}};
    for (const auto& tri : kIdx) {
        for (int k = 0; k < 3; ++k) {
            t.X[k] = fm::iround(fm::clamp(cxs[tri[k]], -kCoordClamp, kCoordClamp) * kSub);
            t.Y[k] = fm::iround(fm::clamp(cys[tri[k]], -kCoordClamp, kCoordClamp) * kSub);
            t.z[k] = v->win[2], t.q[k] = v->win[3], t.a[k] = attr(v);
        }
        raster(t);
    }
}

} // namespace gpu::sw::detail
