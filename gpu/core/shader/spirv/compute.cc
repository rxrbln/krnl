// SPIR-V frontend: compute shaders (storage buffers, shared memory, storage images, atomics, barriers)
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "core/shader/spirv/front.h"

namespace gpu::shader::spv {
namespace {

constexpr uint32_t kMaxMemBytes = 1u << 28;

uint8_t image_coords(TexTarget t) {
    return is_1d(t) ? 1 : t == TexTarget::k2D || t == TexTarget::k1DArray ? 2 : 3;
}

} // namespace

// Workgroup variables: packed, every scalar takes one dword.
uint32_t Front::mem_size(uint32_t tid, uint32_t depth) {
    const Type* t = ty(tid);
    if (!t || depth > kMaxTypeDepth) return kNo;
    uint64_t n = 0;
    switch (t->kind) {
    case kTBool: case kTInt: case kTFloat: return 4;
    case kTVec: return t->comps * 4u;
    case kTMat: return t->count * t->comps * 4u;
    case kTArr: {
        const uint32_t cnt = t->count, e = mem_size(t->elem, depth + 1);
        if (e == kNo) return kNo;
        n = uint64_t{e} * cnt;
        break;
    }
    case kTStruct: {
        const uint32_t first = t->first, cnt = t->count;
        for (uint32_t i = 0; i < cnt; ++i) {
            const uint32_t e = mem_size(members_[first + i].type, depth + 1);
            if (e == kNo) return kNo;
            n += e;
        }
        break;
    }
    default: return kNo;
    }
    return n > kMaxMemBytes ? kNo : static_cast<uint32_t>(n);
}

uint32_t Front::sbuf_key(uint32_t var, uint32_t elem, bool writes) {
    for (uint32_t i = 0; i < sbufs_.size(); ++i)
        if (sbufs_[i].var == var && sbufs_[i].elem == elem) {
            sbufs_[i].writes |= writes;
            return i;
        }
    if (sbufs_.size() >= 32) {
        fail("too many storage buffers");
        return kNo;
    }
    if (!sbufs_.push({var, elem, kNo, writes})) {
        fail("out of memory");
        return kNo;
    }
    return static_cast<uint32_t>(sbufs_.size() - 1);
}

bool Front::img_unit(const Res& r, bool writes, uint8_t& unit, const Type*& it) {
    it = ty(r.itype);
    if (!it || it->kind != kTImage || r.ivar == kNo) return fail("image operation without image");
    if (r.dyn != kNo) return fail("dynamic storage image indexing unsupported");
    if (it->ms || it->sampled != 2) return fail("not a storage image");
    ImageBinding b;
    const bool arr = it->arrayed;
    switch (it->dim) {
    case Dim1D: b.target = arr ? TexTarget::k1DArray : TexTarget::k1D; break;
    case Dim2D: b.target = arr ? TexTarget::k2DArray : TexTarget::k2D; break;
    case Dim3D: if (arr) return fail("arrayed 3D image"); b.target = TexTarget::k3D; break;
    case DimCube:
        if (arr && !opt_.cube_arrays) return fail("cube map arrays not supported by the device");
        b.target = TexTarget::k2DArray;
        break;
    case DimBuffer: if (arr) return fail("arrayed texel buffer"); b.target = TexTarget::kBuffer, b.buffer = true; break;
    default: return fail("unsupported storage image dimension", it->dim);
    }
    b.ret = it->scalar == kTFloat ? TexRet::kFloat : it->sign ? TexRet::kInt : TexRet::kUint;
    b.format = it->format, b.writes = writes;
    for (uint32_t i = 0; i < imgs_.size(); ++i) {
        ImgKey& k = imgs_[i];
        if (k.var == r.ivar && k.elem == r.ielem) {
            if (k.info.target != b.target) return fail("image used with conflicting types");
            k.info.writes |= writes;
            unit = static_cast<uint8_t>(i);
            return true;
        }
    }
    if (imgs_.size() >= 32) return fail("too many storage images");
    if (!imgs_.push({r.ivar, r.ielem, b})) return fail("out of memory");
    unit = static_cast<uint8_t>(imgs_.size() - 1);
    return true;
}

Src Front::mem_addr(const Ptr& p, uint32_t boff) {
    const Var& v = vars_[p.var];
    if (v.backing == kBShared) boff += v.base;
    if (p.dyn == kNo) return imm_s(boff);
    const Src d = rsrc(p.dyn, swz_rep(p.dyn_c));
    return boff ? op2(Op::kIAdd, 1, d, imm_s(boff)) : d;
}

// Loads into srcs_[base + slot] or stores value vid (from slot base) leaf vector by leaf vector, with the explicit
// layout of storage blocks or the packed layout of workgroup variables.
bool Front::mem_access(const Ptr& p0, uint32_t type, uint32_t base, uint32_t vid, bool st) {
    const bool sh = vars_[p0.var].backing == kBShared;
    uint8_t unit = 0;
    if (!sh) {
        const uint32_t key = sbuf_key(p0.var, p0.elem, st);
        if (key == kNo) return false;
        unit = static_cast<uint8_t>(key);
    }
    const Op ld = sh ? Op::kLdS : Op::kLdG, sto = sh ? Op::kStS : Op::kStG;
    Vec<BufItem>& stk = item_stack_;
    const size_t st_base = stk.size();
    stk.push({type, p0.off, p0.cstride, p0.mstride, 0, p0.row_major});
    while (stk.size() > st_base && ok()) {
        const BufItem it = stk.back();
        stk.pop();
        const Type* t = ty(it.tid);
        if (!t) return false;
        switch (t->kind) {
        case kTStruct: {
            uint32_t off = 0;
            const uint32_t first = t->first, cnt = t->count;
            for (uint32_t i = 0; i < cnt; ++i) {
                const Member mb = members_[first + i];
                uint32_t moff = off;
                if (sh) {
                    const uint32_t e = mem_size(mb.type);
                    if (e == kNo) return fail("bad workgroup variable type");
                    off += e;
                } else {
                    if (mb.d.offset == kNo) return fail("block member without Offset");
                    moff = mb.d.offset;
                }
                if (uint64_t{it.off} + moff > kMaxMemBytes) return fail("offset too large");
                const Type* mt = ty(mb.type);
                const uint32_t ms = sh ? (mt && mt->kind == kTMat ? mt->comps * 4u : 0) : mb.d.matrix_stride;
                stk.push({mb.type, it.off + moff, 4, ms, it.slot + mb.slot, static_cast<uint8_t>(!sh && (mb.d.flags & kDRowMajor))});
            }
            continue;
        }
        case kTArr: {
            const Type* e = ty(t->elem);
            const uint32_t stride = sh ? mem_size(t->elem) : t->stride;
            if (!e || !stride || stride == kNo) return fail("array without ArrayStride");
            const uint32_t es = e->slots, cnt = t->count, et = t->elem;
            if (es == kNo || uint64_t{it.off} + uint64_t{stride} * cnt > kMaxMemBytes) return fail("array too large");
            for (uint32_t i = 0; i < cnt; ++i) stk.push({et, it.off + i * stride, 4, it.mstride, it.slot + i * es, it.row_major});
            continue;
        }
        case kTMat: {
            const uint32_t ms = sh ? t->comps * 4u : it.mstride;
            if (!ms) return fail("matrix without MatrixStride");
            const uint32_t cols = t->count, et = t->elem;
            for (uint32_t c = 0; c < cols; ++c)
                stk.push({et, it.off + (it.row_major ? c * 4 : c * ms), it.row_major ? ms : 4, ms, it.slot + c, 0});
            continue;
        }
        case kTBool: case kTInt: case kTFloat: case kTVec: break;
        default: return fail("bad storage member type");
        }
        const uint8_t n = t->comps;
        const bool bl = t->scalar == kTBool;
        if (it.off & 3) return fail("misaligned storage member");
        if (st) {
            Src v = vsrc(vid, base + it.slot);
            if (bl) v = op2(Op::kAnd, n, v, imm_s(1));
            if (it.cstride == 4) {
                emit(sto, Dst{File::kNone, mask_n(n), false, 0, 0, kNoRel}, mem_addr(p0, it.off), v).unit = unit;
            } else {
                // dword k of a store sits at s0.x + 4k: offset the address back by 4k
                for (uint8_t k = 0; k < n && ok(); ++k)
                    emit(sto, Dst{File::kNone, static_cast<uint8_t>(1u << k), false, 0, 0, kNoRel},
                         mem_addr(p0, it.off + k * it.cstride - k * 4u), v).unit = unit;
            }
        } else {
            const uint32_t tt = temp();
            if (it.cstride == 4) {
                emit(ld, rdst(tt, mask_n(n)), mem_addr(p0, it.off)).unit = unit;
            } else {
                for (uint8_t k = 0; k < n && ok(); ++k)
                    emit(ld, rdst(tt, static_cast<uint8_t>(1u << k)), mem_addr(p0, it.off + k * it.cstride - k * 4u)).unit = unit;
            }
            srcs_[base + it.slot] = bl ? op2(Op::kINe, n, rsrc(tt), imm_s(0)) : rsrc(tt);
        }
    }
    stk.resize(st_base);
    return !stk.failed() || fail("out of memory");
}

bool Front::atomic(const In& in) {
    const uint16_t op = in.op;
    if (m_.stage != Stage::kCompute && !opt_.gfx_stores) return fail("atomics unsupported in vertex and fragment shaders", op);
    const bool stor = op == OpAtomicStore;
    if (in.wc < (stor ? 5u : 6u)) return fail("short instruction", op);
    const Id& pi = id(stor ? in[1] : in[3]);
    if (!ok() || pi.kind != kIdPtr) return fail("atomic on a non-pointer");
    const Ptr p = ptrs_[pi.a];
    const Type* pt = ty(p.type);
    if (!pt || pt->kind != kTInt) return fail("atomic on a non-integer");
    const Var& v = vars_[p.var];
    const bool img = p.texel != kNo, sh = v.backing == kBShared;
    if (!img && v.backing != kBSsbo && !sh) return fail("atomic on unsupported storage", v.sc);
    AtomOp a = AtomOp::kAdd;
    Src val, cmp;
    if (!stor && op != OpAtomicLoad) {
        switch (op) {
        case OpAtomicExchange: a = AtomOp::kXchg; break;
        case OpAtomicCompareExchange:
        case OpAtomicCompareExchangeWeak:
            if (in.wc < 9) return fail("short instruction", op);
            a = AtomOp::kCmpXchg, val = comp(vsrc(in[7]), 0), cmp = comp(vsrc(in[8]), 0);
            break;
        case OpAtomicIIncrement: val = imm_s(1); break;
        case OpAtomicIDecrement: val = imm_s(~0u); break;
        case OpAtomicIAdd: break;
        case OpAtomicISub: val = op1(Op::kINeg, 1, comp(vsrc(in[6]), 0)); break;
        case OpAtomicSMin: case OpAtomicUMin: a = op == OpAtomicSMin ? AtomOp::kIMin : AtomOp::kUMin; break;
        case OpAtomicSMax: case OpAtomicUMax: a = op == OpAtomicSMax ? AtomOp::kIMax : AtomOp::kUMax; break;
        case OpAtomicAnd: a = AtomOp::kAnd; break;
        case OpAtomicOr: a = AtomOp::kOr; break;
        case OpAtomicXor: a = AtomOp::kXor; break;
        default: return fail("unsupported atomic", op);
        }
        if (val.file == File::kNone) {
            if (in.wc < 7) return fail("short instruction", op);
            val = comp(vsrc(in[6]), 0);
        }
        if (cmp.file == File::kNone) cmp = imm_s(0);
    }
    const Src sv = stor ? comp(vsrc(in[4]), 0) : Src{};
    const uint32_t t = stor ? 0 : temp();
    const Op ld = img ? Op::kLdImg : sh ? Op::kLdS : Op::kLdG, sto = img ? Op::kStImg : sh ? Op::kStS : Op::kStG;
    const Op at = img ? Op::kAtomImg : sh ? Op::kAtomS : Op::kAtomG;
    // one element of a dynamically indexed array of buffers or images
    auto one = [&](const Ptr& q, const Res* r) {
        uint8_t unit = 0;
        Src addr;
        if (img) {
            const Type* it;
            if (!img_unit(*r, op != OpAtomicLoad, unit, it)) return false;
            addr = rsrc(texels_[q.texel].coord);
        } else {
            if (!sh) {
                const uint32_t key = sbuf_key(q.var, q.elem, op != OpAtomicLoad);
                if (key == kNo) return false;
                unit = static_cast<uint8_t>(key);
            }
            addr = mem_addr(q, q.off);
        }
        auto tag = [&](Inst& i) {
            i.unit = unit;
            if (img) i.target = imgs_[unit].info.target;
        };
        if (stor) {
            tag(emit(sto, Dst{File::kNone, static_cast<uint8_t>(img ? 0xf : 1), false, 0, 0, kNoRel}, addr, sv));
        } else if (op == OpAtomicLoad) {
            tag(emit(ld, rdst(t, img ? 0xf : 1), addr));
        } else {
            Inst& i = emit(at, rdst(t, 1), addr, val, cmp);
            tag(i);
            i.atom = a;
        }
        return ok();
    };
    const bool dyn = img ? texels_[p.texel].r.dyn != kNo : p.edyn != kNo;
    if (dyn && !stor) emit(Op::kMov, rdst(t, 1), imm_s(0));
    const bool done = img ? each_res(texels_[p.texel].r, [&](const Res& r) { return one(p, &r); })
                          : each_elem(p, [&](const Ptr& q) { return one(q, nullptr); });
    if (!done) return false;
    if (!stor) set_src(in[2], in[1], rsrc(t, swz_rep(0)));
    return ok();
}

bool Front::barrier(const In& in) {
    const bool cs = m_.stage == Stage::kCompute, tc = m_.stage == Stage::kTessCtrl;
    if (in.op == OpMemoryBarrier) {
        // Graphics stages without stores have nothing to order
        if (cs || opt_.gfx_stores) emit(Op::kMemBar);
        return ok();
    }
    if (!cs && !tc) return fail("control barriers need compute or tessellation shaders", in.op);
    uint32_t exec = 0, sem = 0;
    if (in.wc < 4 || !const_u32(in[1], exec) || !const_u32(in[3], sem)) return fail("bad OpControlBarrier");
    if (exec == ScopeWorkgroup) emit(Op::kBarrier);
    else if (cs && sem) emit(Op::kMemBar);
    return ok();
}

bool Front::texel_ptr(const In& in) {
    if (m_.stage != Stage::kCompute && !(opt_.gfx_stores && opt_.gfx_images))
        return fail("image atomics unsupported in vertex and fragment shaders", in.op);
    if (in.wc < 6) return fail("short instruction", in.op);
    const Id& ii = id(in[3]);
    const Type* rt = ty(in[1]);
    if (!ok() || ii.kind != kIdPtr || !rt || rt->kind != kTPtr) return fail("bad OpImageTexelPointer");
    const Ptr ip = ptrs_[ii.a];
    if (vars_[ip.var].backing != kBRes) return fail("bad OpImageTexelPointer image");
    uint32_t sample = 0;
    if (!const_u32(in[5], sample) || sample) return fail("multisampled image atomics unsupported");
    TexelPtr tp;
    tp.r.ivar = ip.var, tp.r.ielem = ip.elem, tp.r.itype = ip.type;
    uint8_t unit;
    const Type* it;
    if (!img_unit(tp.r, true, unit, it)) return false; // the first element gives the coordinates
    if (ip.dyn != kNo) {
        const Type* vt = ty(vars_[ip.var].type);
        if (!vt || vt->elems <= ip.elem) return fail("bad OpImageTexelPointer image");
        tp.r.dyn = ip.dyn, tp.r.dyn_c = ip.dyn_c, tp.r.count = vt->elems - ip.elem;
    }
    const uint8_t nc = image_coords(imgs_[unit].info.target);
    const Type* ct = val_type(in[4]);
    if (!ct || ct->scalar != kTInt || ct->comps < nc) return fail("bad image coordinate");
    tp.coord = temp();
    emit(Op::kMov, rdst(tp.coord), imm_s(0));
    emit(Op::kMov, rdst(tp.coord, mask_n(nc)), vsrc(in[4]));
    Ptr p;
    p.var = ip.var, p.type = rt->elem, p.texel = static_cast<uint32_t>(texels_.size());
    if (!texels_.push(tp) || !ptrs_.push(p)) return fail("out of memory");
    Id& x = ids_[in[2]];
    x.kind = kIdPtr, x.type = in[1], x.a = static_cast<uint32_t>(ptrs_.size() - 1);
    return ok();
}

// OpImageQuerySize of storage images and texel buffers: the bound view size, which libvk keeps in the sizes cbuf
bool Front::image_size_cs(const In& in) {
    const Type* rt = ty(in[1]);
    if (!rt || rt->scalar != kTInt || rt->slots != 1) return fail("bad image size query");
    const Res r = res_[id(in[3]).a];
    const uint32_t t = r.dyn != kNo ? temp() : 0;
    if (r.dyn != kNo) emit(Op::kMov, rdst(t), imm_s(0));
    Src size;
    const bool done = each_res(r, [&](const Res& q) {
        uint8_t unit;
        const Type* it;
        if (!img_unit(q, false, unit, it)) return false;
        uint32_t& so = imgs_[unit].info.size_offset;
        if (so == kNoBinding) {
            nsizes_ = (nsizes_ + 3) & ~3u;
            so = nsizes_ * 4, nsizes_ += 4;
        }
        size = csrc(kSizesBuf, so / 16);
        if (r.dyn != kNo) emit(Op::kMov, rdst(t), size);
        return ok();
    });
    if (!done) return false;
    set_src(in[2], in[1], r.dyn != kNo ? rsrc(t) : size);
    return ok();
}

// OpImageRead / OpImageWrite of storage images and storage texel buffers
bool Front::image_cs(const In& in) {
    const bool wr = in.op == OpImageWrite;
    if (in.wc < (wr ? 4u : 5u)) return fail("short instruction", in.op);
    const uint32_t iid = wr ? in[1] : in[3], cid = wr ? in[2] : in[4];
    const uint32_t mask_at = wr ? 4 : 5;
    if (in.wc > mask_at && in[mask_at]) return fail("unsupported image operand", in[mask_at]);
    const Id& ii = id(iid);
    if (!ok() || ii.kind != kIdRes) return fail("image operand is not a resource", iid);
    const Res r = res_[ii.a];
    Res r0 = r;
    r0.dyn = kNo;
    uint8_t unit;
    const Type* it;
    if (!img_unit(r0, wr, unit, it)) return false; // the first element gives the coordinates
    const TexTarget tgt = imgs_[unit].info.target;
    const uint8_t nc = image_coords(tgt);
    const Type* ct = val_type(cid);
    if (!ct || ct->slots != 1 || ct->scalar != kTInt || ct->comps < nc) return fail("bad image coordinate");
    const uint32_t c = temp();
    emit(Op::kMov, rdst(c), imm_s(0));
    emit(Op::kMov, rdst(c, mask_n(nc)), vsrc(cid));
    if (wr) {
        const Type* vt = val_type(in[3]);
        if (!vt || vt->slots != 1) return fail("bad image texel");
        Src v = vsrc(in[3]);
        if (vt->comps < 4) {
            const uint32_t d = temp();
            emit(Op::kMov, rdst(d), it->scalar == kTFloat ? imm4f(0.0f, 0.0f, 0.0f, 1.0f) : imm4(0, 0, 0, 1));
            emit(Op::kMov, rdst(d, mask_n(vt->comps)), v);
            v = rsrc(d);
        }
        return each_res(r, [&](const Res& q) {
            uint8_t u;
            const Type* qt;
            if (!img_unit(q, true, u, qt)) return false;
            Inst& i = emit(Op::kStImg, Dst{File::kNone, kMaskAll, false, 0, 0, kNoRel}, rsrc(c), v);
            i.unit = u, i.target = tgt;
            return ok();
        });
    }
    const uint32_t t = temp();
    if (r.dyn != kNo) emit(Op::kMov, rdst(t), imm_s(0));
    const bool done = each_res(r, [&](const Res& q) {
        uint8_t u;
        const Type* qt;
        if (!img_unit(q, false, u, qt)) return false;
        Inst& i = emit(Op::kLdImg, rdst(t), rsrc(c));
        i.unit = u, i.target = tgt;
        return ok();
    });
    if (!done) return false;
    set_src(in[2], in[1], rsrc(t));
    return ok();
}

bool Front::compute_input(uint32_t builtin, Sem& sem) {
    switch (builtin) {
    case BiLocalInvocationId: sem = Sem::kLocalId; return true;
    case BiWorkgroupId: sem = Sem::kGroupId; return true;
    case BiNumWorkgroups: sem = Sem::kNumGroups; return true;
    case BiGlobalInvocationId: sem = Sem::kGlobalId; return true;
    case BiLocalInvocationIndex: sem = Sem::kLocalIndex; return true;
    default: return fail("unsupported compute input built-in", builtin);
    }
}

// Workgroup size: a WorkgroupSize built-in constant overrides LocalSize / LocalSizeId.
bool Front::compute_modes() {
    for (uint32_t k = 0; k < 3; ++k)
        if (local_id_[k] != kNo && !const_u32(local_id_[k], local_size_[k])) return fail("bad LocalSizeId");
    for (uint32_t x = 1; x < ids_.size(); ++x) {
        if (ids_[x].kind != kIdConst || deco_index_[x] == kNo || deco(x).builtin != BiWorkgroupSize) continue;
        const Type* t = ty(ids_[x].type);
        if (!t || t->kind != kTVec || t->comps != 3 || t->scalar != kTInt) return fail("bad WorkgroupSize constant");
        const uint32_t* c = cslot(x, 0);
        for (uint32_t k = 0; k < 3; ++k) local_size_[k] = c[k];
    }
    uint64_t n = 1;
    for (uint32_t k = 0; k < 3; ++k) {
        if (!local_size_[k]) return fail("zero workgroup size");
        n *= local_size_[k];
        m_.local_size[k] = local_size_[k];
    }
    if (n > 1024) return fail("workgroup too large", static_cast<uint32_t>(n > 0xffffffffu ? 0xffffffffu : n));
    m_.shared_bytes = shared_;
    return ok();
}

bool Front::assign_compute() {
    Vec<uint32_t> idx;
    auto less3 = [](auto kf, uint32_t a, uint32_t b) {
        for (uint32_t k = 0; k < 3; ++k)
            if (kf(a, k) != kf(b, k)) return kf(a, k) < kf(b, k);
        return false;
    };
    // Storage buffers ranked by (set, binding, element)
    for (uint32_t i = 0; i < sbufs_.size(); ++i) idx.push(i);
    auto skey = [&](uint32_t i, uint32_t k) -> uint32_t {
        const Deco& d = deco(vars_[sbufs_[i].var].id);
        return k == 0 ? d.set : k == 1 ? d.binding : sbufs_[i].elem;
    };
    if (idx.failed() || !sort_idx(idx, [&](uint32_t a, uint32_t b) { return less3(skey, a, b); })) return fail("out of memory");
    Vec<uint8_t> sunit, iunit;
    if (!sunit.resize(sbufs_.size()) || !iunit.resize(imgs_.size())) return fail("out of memory");
    uint32_t rank = 0;
    for (uint32_t i = 0; i < idx.size(); ++i) {
        if (i && less3(skey, idx[i - 1], idx[i])) ++rank;
        const SbufKey& s = sbufs_[idx[i]];
        const Deco& d = deco(vars_[s.var].id);
        int u = static_cast<int>(rank);
        if (opt_.resolver && opt_.resolver->sbuf) u = opt_.resolver->sbuf(opt_.resolver->ctx, d.set, d.binding, s.elem);
        if (u < 0 || u > 31) return fail("storage buffer binding out of range", static_cast<uint32_t>(u));
        if (m_.stage != Stage::kCompute && u >= opt_.gfx_storage_buffers)
            return fail("too many storage buffers in a graphics stage", static_cast<uint32_t>(u));
        if (m_.stage != Stage::kCompute && s.writes && !opt_.gfx_stores) return fail("storage buffer stores in a graphics stage");
        sunit[idx[i]] = static_cast<uint8_t>(u);
        m_.sbuf(static_cast<uint8_t>(u), s.writes);
        if (refl_) {
            SbufBinding b;
            b.set = d.set, b.binding = d.binding, b.index = s.elem, b.unit = static_cast<uint8_t>(u), b.writes = s.writes;
            b.size_offset = s.size_off == kNo ? kNoBinding : s.size_off;
            refl_->sbufs.push(b);
        }
    }
    // Storage images ranked the same way
    idx.clear();
    for (uint32_t i = 0; i < imgs_.size(); ++i) idx.push(i);
    auto ikey = [&](uint32_t i, uint32_t k) -> uint32_t {
        const Deco& d = deco(vars_[imgs_[i].var].id);
        return k == 0 ? d.set : k == 1 ? d.binding : imgs_[i].elem;
    };
    if (idx.failed() || !sort_idx(idx, [&](uint32_t a, uint32_t b) { return less3(ikey, a, b); })) return fail("out of memory");
    for (uint32_t i = 0; i < idx.size(); ++i) {
        ImgKey& k = imgs_[idx[i]];
        const Deco& d = deco(vars_[k.var].id);
        k.info.set = d.set, k.info.binding = d.binding, k.info.index = k.elem, k.info.unit = static_cast<uint8_t>(i);
        int u = static_cast<int>(i);
        if (opt_.resolver && opt_.resolver->image) u = opt_.resolver->image(opt_.resolver->ctx, k.info);
        if (u < 0 || u > 31) return fail("image unit out of range", static_cast<uint32_t>(u));
        if (m_.stage != Stage::kCompute && u >= opt_.gfx_images)
            return fail("too many storage images in a graphics stage", static_cast<uint32_t>(u));
        if (m_.stage != Stage::kCompute && k.info.writes && !opt_.gfx_stores) return fail("image stores in a graphics stage");
        for (uint32_t j = 0; j < i; ++j)
            if (iunit[idx[j]] == u) return fail("duplicate image unit", static_cast<uint32_t>(u));
        iunit[idx[i]] = static_cast<uint8_t>(u);
        k.info.unit = static_cast<uint8_t>(u);
        m_.image(k.info.unit, k.info.target, k.info.ret, k.info.writes);
        if (refl_) refl_->images.push(k.info);
    }
    for (Inst& in : m_.code) {
        const Op o = in.op;
        if (o == Op::kLdG || o == Op::kStG || o == Op::kAtomG) {
            if (in.unit >= sunit.size()) return fail("internal: bad storage buffer");
            in.unit = sunit[in.unit];
        } else if (o == Op::kLdImg || o == Op::kStImg || o == Op::kAtomImg) {
            if (in.unit >= iunit.size()) return fail("internal: bad image");
            in.unit = iunit[in.unit];
        }
    }
    if (refl_) {
        for (uint32_t k = 0; k < 3; ++k) refl_->local_size[k] = m_.local_size[k];
        refl_->shared_bytes = m_.shared_bytes;
    }
    return !m_.failed() || fail("out of memory");
}

} // namespace gpu::shader::spv
