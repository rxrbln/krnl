// AMD Radeon GCN (GFX6 SI / GFX7 CIK / GFX8 VI / GFX9 wave64) shader IR instruction selection
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/amd-gcn/gcn_cg_internal.h"

namespace fb::gcn::cg {

// --- storage buffers and shared memory ---

// Dword c at s0.x + 4c of storage buffer `unit` or shared memory; unaligned or out-of-range dwords read 0 and are not
// written (gpu::sw compute). Buffers: unaligned lanes move past the V# range (num_records = size & ~3), which drops
// the access; atomics also mask their result. Shared memory: EXEC holds the lanes inside for each dword.
// Graphics stages: kGcnGfxSbufs V#s in the table at the address in the texture table; fragment shaders store and add
// only for the live pixels, not the helper lanes (r_live, as ACO's exact mode)
bool Cg::emit_mem(const S::Inst& ins) {
    const S::Op op = ins.op;
    if (!cs && (op == S::Op::kLdS || op == S::Op::kStS || op == S::Op::kAtomS || (op == S::Op::kBarrier && !tcs)))
        return false;
    if (op == S::Op::kLdImg || op == S::Op::kStImg || op == S::Op::kAtomImg) return emit_img(ins);
    if (op == S::Op::kBarrier || op == S::Op::kMemBar) {
        sopp(kPWait, 0x0070u); // vmcnt(0) lgkmcnt(0)
        if (op == S::Op::kBarrier) {
            sopp(kPBarrier);
        } else { // L1 invalidate: buffer_wbinvl1 (SI), buffer_wbinvl1_vol (CIK / VI)
            MInst m;
            m.k = Mk::kMubuf, m.op = gen == GcnGen::kSi ? 0x71u : gen == GcnGen::kCik ? 0x70u : 0x3Fu;
            put(m);
        }
        return true;
    }
    const bool glob = op == S::Op::kLdG || op == S::Op::kStG || op == S::Op::kAtomG;
    const bool atom = op == S::Op::kAtomG || op == S::Op::kAtomS, store = op == S::Op::kStG || op == S::Op::kStS;
    const bool cx = atom && ins.atom == S::AtomOp::kCmpXchg;
    if ((glob && ins.unit >= gpu::pipe::kMaxStorageBufs) || static_cast<uint8_t>(ins.atom) > 9u) return false;
    if (!cs && ins.unit >= kGcnGfxSbufs) return false;
    const uint8_t mask = atom ? 1u : ins.dst.mask & 0xFu;
    const bool result = !store && ins.dst.file != S::File::kNone;
    if (atom && result && (ins.dst.mask & ~1u)) return false;
    auto src = [&](uint8_t i, uint8_t c) { return vgpr(fetch(ins.src[i], S::swz_comp(ins.src[i].swizzle, c), false)); };
    const Opd a = src(0, 0);
    Opd val[4], cmp, res[4];
    for (uint8_t c = 0; c < 4; ++c)
        if ((store || atom) && (mask >> c & 1u)) val[c] = src(1, c);
    if (cx) cmp = src(2, 0);
    if (result && !plan_dst(ins.dst, Haz::kNone)) return false;
    Opd helpers; // the wave's EXEC while a fragment shader's memory write runs without its helper lanes
    meta.writes_mem |= store || atom;
    if (fs && (store || atom)) {
        helpers = R(vreg(Rc::kS, 2, 2));
        sop1(kSMovB64, helpers, H(kExec));
        sop2(kSAndB64, H(kExec), H(kExec), R(r_live));
    }
    const Opd lo = tv(), al = R(vreg(Rc::kS, 2, 2));
    valu(VOp::kAnd, lo, L(3u), a);
    valu(VOp::kCmpEqU, al, H(kInl0), lo);
    if (glob) {
        const Opd desc = sbuf_desc(ins.unit);
        Opd in = al;
        if (atom) {
            const Opd lt = R(vreg(Rc::kS, 2, 2));
            in = R(vreg(Rc::kS, 2, 2));
            valu(VOp::kCmpGtU, lt, R(desc.v, 2), a); // a < num_records
            sop2(kSAndB64, in, al, lt);
        }
        const Opd sel = tv();
        valu(VOp::kCndmask, sel, L(0xFFFFFFF0u), a, in);
        if (atom) {
            const Opd g = R(vreg(Rc::kV, cx ? 2 : 1, 1)); // returns the old value in its first register
            copy(R(g.v, 0), val[0]);
            if (cx) copy(R(g.v, 1), cmp);
            MInst m;
            m.k = Mk::kMubuf, m.op = sop(kBufAtom[static_cast<uint8_t>(ins.atom)]), m.d = g, m.s[1] = sel, m.s[2] = desc;
            m.s[3] = H(kInl0), m.fl = kFOffen | kFAtom | kFDefReads;
            put(m);
            wait_vm();
            res[0] = tv();
            valu(VOp::kCndmask, res[0], H(kInl0), R(g.v, 0), in);
        } else {
            for (uint8_t c = 0; c < 4; ++c) {
                if (!(mask >> c & 1u)) continue;
                if (!store) res[c] = tv();
                mubuf(store ? kBufStore1 : kBufLoad1, store ? val[c] : res[c], sel, desc, H(kInl0), 4u * c,
                      static_cast<uint16_t>(kFOffen | (store ? kFStore : 0)));
            }
            if (!store) wait_vm();
        }
    } else {
        const uint32_t s4 = ir.shared_bytes & ~3u;
        meta.lds_bytes = (ir.shared_bytes + 3u) & ~3u;
        Opd ac[4], in[4], raw[4];
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(mask >> c & 1u)) continue;
            ac[c] = a;
            if (c) ac[c] = tv(), valu(VOp::kAddI, ac[c], L(4u * c), a);
            const Opd lt = R(vreg(Rc::kS, 2, 2));
            in[c] = R(vreg(Rc::kS, 2, 2));
            valu(VOp::kCmpGtU, lt, L(s4), ac[c]);
            sop2(kSAndB64, in[c], al, lt);
        }
        // each dword with the lanes it is inside of
        const Opd save = R(vreg(Rc::kS, 2, 2));
        sop1(kSMovB64, save, H(kExec));
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(mask >> c & 1u)) continue;
            sop2(kSAndB64, H(kExec), save, in[c]);
            MInst m;
            m.k = Mk::kDs, m.s[0] = ac[c], m.fl = kFEarly;
            if (store) {
                m.op = kDsWrite, m.s[1] = val[c];
            } else {
                raw[c] = tv(), m.d = raw[c];
                m.op = atom ? kDsAtom[static_cast<uint8_t>(ins.atom)] : kDsRead;
                if (atom) m.s[1] = cx ? cmp : val[0], m.s[2] = cx ? val[0] : Opd{}; // ds_cmpst: DATA0 compare, DATA1 new
            }
            put(m);
        }
        sop1(kSMovB64, H(kExec), save);
        if (!store) {
            wait_lgkm();
            for (uint8_t c = 0; c < 4; ++c)
                if (mask >> c & 1u) res[c] = tv(), valu(VOp::kCndmask, res[c], H(kInl0), raw[c], in[c]);
        }
    }
    if (helpers.k != Opd::kNo) sop1(kSMovB64, H(kExec), helpers);
    if (result) {
        for (uint8_t c = 0; c < 4; ++c)
            if ((ins.dst.mask >> c & 1u) && res[c].k != Opd::kNo) write(c, res[c], false);
        commit_dst(ins.dst);
    }
    return ok;
}

// Storage image texel (x, y, layer / slice per target): MIMG with the entry's T#, or at (x << shift) + y * pitch +
// z * slice of its format V#; EXEC holds the lanes inside the level, others read 0 and do not write (gpu::sw
// compute); atomics only on 32-bit integer texels
bool Cg::emit_img(const S::Inst& ins) {
    const S::Op op = ins.op;
    uint32_t e = 0;
    while (e < ir.images.size() && ir.images[e].unit != ins.unit) ++e;
    if (e >= ir.images.size() || e >= kGcnMaxImages || static_cast<uint8_t>(ins.atom) > 9u) return false;
    const bool atom = op == S::Op::kAtomImg, store = op == S::Op::kStImg;
    const bool cx = atom && ins.atom == S::AtomOp::kCmpXchg;
    meta.writes_mem |= store || atom;
    const bool result = !store && ins.dst.file != S::File::kNone;
    if (atom && result && (ins.dst.mask & ~1u)) return false;
    uint8_t yc = 0xFF, zc = 0xFF; // coordinate components of y and of the layer / slice
    switch (ins.target) {
        case S::TexTarget::k1D: case S::TexTarget::kBuffer: break;
        case S::TexTarget::k1DArray: zc = 1; break;
        case S::TexTarget::k2D: yc = 1; break;
        case S::TexTarget::k2DArray: case S::TexTarget::k3D: yc = 1, zc = 2; break;
        default: return false;
    }
    auto src = [&](uint8_t i, uint8_t c) { return vgpr(fetch(ins.src[i], S::swz_comp(ins.src[i].swizzle, c), false)); };
    const Opd x = src(0, 0), y = yc != 0xFF ? src(0, yc) : Opd{}, z = zc != 0xFF ? src(0, zc) : Opd{};
    Opd val[4], cmp;
    for (uint8_t c = 0; c < (store ? 4 : atom ? 1 : 0); ++c) val[c] = src(1, c);
    if (cx) cmp = src(2, 0);
    if (result && !plan_dst(ins.dst, Haz::kNone)) return false;
    const Opd desc = img_desc(e), geo = img_geo(e);
    // lanes inside: x < w, y < h, z < d (and atomics allowed)
    Opd in = R(vreg(Rc::kS, 2, 2));
    valu(VOp::kCmpGtU, in, R(geo.v, 0), x);
    const Opd dims[2] = {y, z};
    for (uint8_t k = 0; k < 2; ++k) {
        if (dims[k].k == Opd::kNo) continue;
        const Opd lt = R(vreg(Rc::kS, 2, 2)), both = R(vreg(Rc::kS, 2, 2));
        valu(VOp::kCmpGtU, lt, R(geo.v, 1u + k), dims[k]);
        sop2(kSAndB64, both, in, lt);
        in = both;
    }
    if (atom) {
        const Opd ok32 = R(vreg(Rc::kS, 2, 2)), both = R(vreg(Rc::kS, 2, 2));
        // exchanges also on 32-bit float texels (kPipeFeat2FloatExchange), the bits moved as they are
        if (ins.atom == S::AtomOp::kXchg) valu(VOp::kCmpNeU, ok32, R(geo.v, 6), vgpr(H(kInl0)));
        else valu(VOp::kCmpEqU, ok32, R(geo.v, 6), vgpr(H(128u + 1u)));
        sop2(kSAndB64, both, in, ok32);
        in = both;
    }
    if (fs && (store || atom)) { // the live pixels only, not the helper lanes
        const Opd both = R(vreg(Rc::kS, 2, 2));
        sop2(kSAndB64, both, in, R(r_live));
        in = both;
    }
    // the T# lanes and the V# lanes
    const Opd tm = R(vreg(Rc::kS, 2, 2)), in_t = R(vreg(Rc::kS, 2, 2)), in_b = R(vreg(Rc::kS, 2, 2));
    valu(VOp::kCmpNeU, tm, R(geo.v, 7), vgpr(H(kInl0)));
    sop2(kSAndB64, in_t, in, tm);
    sop2(kSAndn2B64, in_b, in, tm);
    Opd crd[3] = {x};
    uint32_t nc = 1;
    if (y.k != Opd::kNo) crd[nc++] = y;
    if (z.k != Opd::kNo) crd[nc++] = z;
    const Opd addr = collect(crd, nc);
    Opd off = tv();
    valu(VOp::kLshlrev, off, R(geo.v, 5), x);
    for (uint8_t k = 0; k < 2; ++k) {
        if (dims[k].k == Opd::kNo) continue;
        const Opd p = tv(), sum = tv();
        valu(VOp::kMulLoU, p, R(geo.v, 3u + k), dims[k]);
        valu(VOp::kAddI, sum, off, p);
        off = sum;
    }
    const Opd g = R(vreg(Rc::kV, store ? 4 : cx ? 2 : 1, 1));
    const Opd raw = store || atom ? g : R(vreg(Rc::kV, 4, 1)), rt = store || atom ? g : R(vreg(Rc::kV, 4, 1));
    if (store)
        for (uint8_t c = 0; c < 4; ++c) copy(R(g.v, c), val[c]);
    if (atom) {
        copy(R(g.v, 0), val[0]);
        if (cx) copy(R(g.v, 1), cmp);
    }
    const Opd save = R(vreg(Rc::kS, 2, 2));
    sop1(kSMovB64, save, H(kExec));
    // MIMG on the T# lanes (DA: the layer of arrays and the slice of 3D, a 2D_ARRAY on GFX6-8 as radeonsi)
    sop2(kSAndB64, H(kExec), save, in_t);
    {
        MInst m;
        m.k = Mk::kMimg, m.s[0] = addr, m.s[1] = desc, m.a = store ? 0xF : atom ? (cx ? 0x3 : 0x1) : 0xF;
        m.fl = static_cast<uint16_t>(kFUnorm | (zc != 0xFF ? kFDa : 0));
        if (store) m.op = kImgStore, m.s[3] = g, m.fl |= kFStore;
        else if (atom) m.op = sop(kImgAtom[static_cast<uint8_t>(ins.atom)]), m.d = g, m.fl |= kFAtom | kFDefReads;
        else m.op = kImgLoad, m.d = rt, m.fl |= kFEarly;
        put(m);
    }
    // MUBUF on the V# lanes
    sop2(kSAndB64, H(kExec), save, in_b);
    if (atom) {
        MInst m;
        m.k = Mk::kMubuf, m.op = sop(kBufAtom[static_cast<uint8_t>(ins.atom)]), m.d = g, m.s[1] = off, m.s[2] = desc;
        m.s[3] = H(kInl0), m.fl = kFOffen | kFAtom | kFDefReads;
        put(m);
    } else {
        mubuf(store ? kBufStoreFmt4 : kBufLoadFmt4, raw, off, desc, H(kInl0), 0,
              static_cast<uint16_t>(kFOffen | (store ? kFStore : 0)));
    }
    sop1(kSMovB64, H(kExec), save);
    if (result) {
        wait_vm();
        for (uint8_t c = 0; c < 4; ++c) {
            if (!(ins.dst.mask >> c & 1u)) continue;
            const Opd r = tv();
            if (atom) {
                valu(VOp::kCndmask, r, H(kInl0), R(raw.v, c), in);
            } else {
                const Opd b = tv();
                valu(VOp::kCndmask, b, H(kInl0), R(raw.v, c), in_b);
                valu(VOp::kCndmask, r, b, R(rt.v, c), in_t);
            }
            write(c, r, false);
        }
        commit_dst(ins.dst);
    }
    return ok;
}

// --- control flow ---

// Masks for the code after a structured CF instruction: EXEC & s_run, inside a loop & active & ~cont
static void restrict_exec(Cg& g) {
    g.sop2(kSAndB64, H(kExec), H(kExec), R(g.r_run));
    if (!g.loops.empty()) {
        const LoopFrame& lf = g.loops.back();
        g.sop2(kSAndB64, H(kExec), H(kExec), R(lf.active));
        g.sop2(kSAndn2B64, H(kExec), H(kExec), R(lf.cont));
    }
}

Opd cond_vcc(Cg& g, const S::Src& s) {
    const Opd x = g.fetch(s, S::swz_comp(s.swizzle, 0), false);
    g.valu(VOp::kCmpNeU, H(kVcc), H(kInl0), x); // VCC = s0.x != 0
    return H(kVcc);
}

bool Cg::emit_cf(const S::Inst& ins) {
    switch (ins.op) {
        case S::Op::kIf: {
            cond_vcc(*this, ins.src[0]);
            IfFrame f{vreg(Rc::kS, 2, 2, kRegSpill), cur_blk(), kNone, false};
            sop1(kSMovB64, R(f.save), H(kExec));
            sop2(kSAndB64, H(kExec), H(kExec), H(kVcc));
            const uint32_t b = new_block();
            edge(f.head_blk, b);
            return ifs.push(f);
        }
        case S::Op::kElse: {
            if (ifs.empty() || ifs.back().has_else) return false;
            IfFrame& f = ifs.back();
            f.then_end = cur_blk();
            f.has_else = true;
            const uint32_t b = new_block();
            edge(f.head_blk, b);
            sop2(kSXorB64, H(kExec), H(kExec), R(f.save));
            restrict_exec(*this);
            return true;
        }
        case S::Op::kEndIf: {
            if (ifs.empty()) return false;
            const IfFrame f = ifs.back();
            ifs.pop();
            const uint32_t last = cur_blk();
            const uint32_t b = new_block();
            edge(last, b);
            if (f.has_else) edge(f.then_end, b);
            else edge(f.head_blk, b);
            sop2(kSAndB64, H(kExec), R(f.save), R(r_run));
            if (!loops.empty()) {
                const LoopFrame& lf = loops.back();
                sop2(kSAndB64, H(kExec), H(kExec), R(lf.active));
                sop2(kSAndn2B64, H(kExec), H(kExec), R(lf.cont));
            }
            return true;
        }
        case S::Op::kLoop: {
            LoopFrame lf{};
            lf.saved = vreg(Rc::kS, 2, 2, kRegSpill);
            lf.active = vreg(Rc::kS, 2, 2, kRegSpill);
            lf.cont = vreg(Rc::kS, 2, 2, kRegSpill);
            sop1(kSMovB64, R(lf.saved), H(kExec));
            sop1(kSMovB64, R(lf.active), H(kExec));
            sop1(kSMovB64, R(lf.cont), H(kInl0));
            const uint32_t pre = cur_blk();
            lf.header_blk = new_block();
            edge(pre, lf.header_blk);
            lf.header_label = new_label();
            lf.exit_label = new_label();
            place_label(lf.header_label);
            branch(kPExecz, lf.exit_label);
            const uint32_t body = new_block();
            edge(lf.header_blk, body);
            lf.brk_first = static_cast<uint32_t>(brk.size());
            cont_first.push(static_cast<uint32_t>(cont.size()));
            return loops.push(lf);
        }
        case S::Op::kBreak: {
            if (loops.empty()) return false;
            const LoopFrame& lf = loops.back();
            sop2(kSAndn2B64, R(lf.active), R(lf.active), H(kExec));
            sop1(kSMovB64, H(kExec), H(kInl0));
            brk.push(cur_blk());
            new_block(); // no logical predecessor
            return true;
        }
        case S::Op::kCont: {
            if (loops.empty()) return false;
            const LoopFrame& lf = loops.back();
            sop2(kSOrB64, R(lf.cont), R(lf.cont), H(kExec));
            sop1(kSMovB64, H(kExec), H(kInl0));
            cont.push(cur_blk());
            new_block();
            return true;
        }
        case S::Op::kEndLoop: {
            if (loops.empty()) return false;
            const LoopFrame lf = loops.back();
            loops.pop();
            const uint32_t body_end = cur_blk();
            const uint32_t latch = new_block();
            edge(body_end, latch);
            for (uint32_t i = cont_first.back(); i < cont.size(); ++i) edge(cont[i], latch);
            cont.resize(cont_first.back());
            cont_first.pop();
            sop2(kSOrB64, H(kExec), H(kExec), R(lf.cont));
            sop2(kSAndB64, H(kExec), H(kExec), R(lf.active));
            sop2(kSAndB64, H(kExec), H(kExec), R(r_run));
            sop1(kSMovB64, R(lf.cont), H(kInl0));
            branch(kPBranch, lf.header_label);
            edge(latch, lf.header_blk);
            const uint32_t exit = new_block();
            place_label(lf.exit_label);
            edge(lf.header_blk, exit);
            for (uint32_t i = lf.brk_first; i < brk.size(); ++i) edge(brk[i], exit);
            brk.resize(lf.brk_first);
            sop2(kSAndB64, H(kExec), R(lf.saved), R(r_run));
            if (!loops.empty()) {
                const LoopFrame& o = loops.back();
                sop2(kSAndB64, H(kExec), H(kExec), R(o.active));
                sop2(kSAndn2B64, H(kExec), H(kExec), R(o.cont));
            }
            return true;
        }
        case S::Op::kRet: {
            has_kill_or_ret = true;
            sop2(kSAndn2B64, R(r_run), R(r_run), H(kExec));
            sop1(kSMovB64, H(kExec), H(kInl0));
            rets.push(cur_blk());
            new_block();
            return true;
        }
        case S::Op::kKill: {
            if (!fs) return false;
            meta.uses_kill = true;
            has_kill_or_ret = true;
            if (ins.src[0].file == S::File::kNone) {
                sop2(kSAndn2B64, R(r_live), R(r_live), H(kExec));
                sop2(kSAndn2B64, R(r_run), R(r_run), H(kExec));
                sop1(kSMovB64, H(kExec), H(kInl0));
            } else {
                cond_vcc(*this, ins.src[0]);
                sop2(kSAndn2B64, H(kExec), H(kExec), H(kVcc));
                sop2(kSAndn2B64, R(r_live), R(r_live), H(kVcc));
                sop2(kSAndn2B64, R(r_run), R(r_run), H(kVcc));
            }
            return true;
        }
        default:
            return false;
    }
}

// --- component-wise ALU ---
bool Cg::emit_alu(const S::Inst& ins) {
    const S::OpInfo& info = S::op_info(ins.op);
    const bool fl = info.cls == S::OpClass::kF;
    const S::Dst& d = ins.dst;
    // Mov and Sel (OpClass kAny) take float modifiers like the IR interpreter
    const bool fm = fl || ins.op == S::Op::kMov || ins.op == S::Op::kSel;
    Opd op[4][3];
    const bool dot = ins.op == S::Op::kDp2 || ins.op == S::Op::kDp3 || ins.op == S::Op::kDp4;
    const uint8_t ndp = ins.op == S::Op::kDp2 ? 2 : ins.op == S::Op::kDp3 ? 3 : 4;
    for (uint8_t c = 0; c < 4; ++c) {
        comp_first[c] = static_cast<uint32_t>(src_regs.size());
        if (!dot && !((d.mask >> c) & 1u)) continue;
        if (dot && c >= ndp) continue;
        for (uint8_t k = 0; k < info.srcs; ++k)
            op[c][k] = fetch(ins.src[k], S::swz_comp(ins.src[k].swizzle, c), fm);
    }
    comp_first[4] = static_cast<uint32_t>(src_regs.size());
    // every component's sequence writes its destination last
    if (!ok || !plan_dst(d, dot ? Haz::kNone : Haz::kLater)) return false;
    const bool sat = d.sat && (fl || ins.op == S::Op::kMov || ins.op == S::Op::kSel);
    if (dot) {
        Opd acc = tv();
        valu(VOp::kMulF, acc, op[0][0], op[0][1]);
        for (uint8_t k = 1; k < ndp; ++k) {
            const Opd n = tv();
            valu(VOp::kMadF, n, op[k][0], op[k][1], acc);
            acc = n;
        }
        for (uint8_t c = 0; c < 4; ++c)
            if ((d.mask >> c) & 1u) write(c, acc, sat);
        commit_dst(d);
        return ok;
    }
    for (uint8_t k = 0; k < 4; ++k) {
        const uint8_t c = dp.order[k];
        if (!((d.mask >> c) & 1u)) continue;
        const Opd D = dp.target[c];
        const Opd a = op[c][0], b = op[c][1], e = op[c][2];
        switch (ins.op) {
            case S::Op::kMov:
                if (regs[D.v].rc == Rc::kS) { // uniform: imm, constant or uniform temp
                    if (a.mods || sat) return false;
                    copy(D, a);
                } else {
                    write(c, a, sat);
                }
                break;
            case S::Op::kSel: {
                if (a.k == Opd::kLit) { // constant condition
                    write(c, a.v ? b : e, sat);
                    break;
                }
                const Opd cnd = R(vreg(Rc::kS, 2, 2));
                valu(VOp::kCmpNeU, cnd, H(kInl0), plain(a));
                if (sat) {
                    const Opd t = tv();
                    valu(VOp::kCndmask, t, e, b, cnd);
                    write(c, t, true);
                } else {
                    valu(VOp::kCndmask, D, e, b, cnd);
                }
                break;
            }
            case S::Op::kAdd: valu(VOp::kAddF, D, a, b, {}, sat); break;
            case S::Op::kMul: valu(VOp::kMulF, D, a, b, {}, sat); break;
            case S::Op::kMin: valu(VOp::kMinF, D, a, b, {}, sat); break;
            case S::Op::kMax: valu(VOp::kMaxF, D, a, b, {}, sat); break;
            case S::Op::kMad: valu(VOp::kMadF, D, a, b, e, sat); break;
            case S::Op::kDiv: {
                const Opd r = tv();
                valu(VOp::kRcp, r, b);
                valu(VOp::kMulF, D, a, r, {}, sat);
                break;
            }
            case S::Op::kPow: { // exp2(b * log2(a))
                const Opd l = tv(), m = tv();
                valu(VOp::kLog, l, a);
                valu(VOp::kMulF, m, l, b);
                valu(VOp::kExp, D, m, {}, {}, sat);
                break;
            }
            case S::Op::kRcp:   valu(VOp::kRcp, D, a, {}, {}, sat); break;
            case S::Op::kRsq:   valu(VOp::kRsq, D, a, {}, {}, sat); break;
            case S::Op::kSqrt:  valu(VOp::kSqrt, D, a, {}, {}, sat); break;
            case S::Op::kExp2:  valu(VOp::kExp, D, a, {}, {}, sat); break;
            case S::Op::kLog2:  valu(VOp::kLog, D, a, {}, {}, sat); break;
            case S::Op::kFloor: valu(VOp::kFloor, D, a, {}, {}, sat); break;
            case S::Op::kCeil:  valu(VOp::kCeil, D, a, {}, {}, sat); break;
            case S::Op::kFract: valu(VOp::kFract, D, a, {}, {}, sat); break;
            case S::Op::kTrunc: valu(VOp::kTrunc, D, a, {}, {}, sat); break;
            case S::Op::kRound: valu(VOp::kRndne, D, a, {}, {}, sat); break;
            case S::Op::kSin:
            case S::Op::kCos: { // v_sin/v_cos take turns: radians / 2pi
                const Opd t = tv();
                valu(VOp::kMulF, t, a, L(f32_bits(0.15915494309189535f)));
                valu(ins.op == S::Op::kSin ? VOp::kSin : VOp::kCos, D, t, {}, {}, sat);
                break;
            }
            case S::Op::kSign: { // (x > 0) - (x < 0)
                const Opd p = tv(), n = tv(), cp = R(vreg(Rc::kS, 2, 2)), cn = R(vreg(Rc::kS, 2, 2));
                valu(VOp::kCmpGtF, cp, a, H(kInl0));
                valu(VOp::kCndmask, p, H(kInl0), H(kInlF1), cp);
                valu(VOp::kCmpLtF, cn, a, H(kInl0));
                valu(VOp::kCndmask, n, H(kInl0), H(kInlF1), cn);
                valu(VOp::kSubF, D, p, n, {}, sat);
                break;
            }
            case S::Op::kDdx:
            case S::Op::kDdy: {
                if (!fs) return false;
                quad_diff(D, a, ins.op == S::Op::kDdx, sat);
                break;
            }
            case S::Op::kSlt: case S::Op::kSle: case S::Op::kSeq: case S::Op::kSne: case S::Op::kSge:
            case S::Op::kSgt: case S::Op::kILt: case S::Op::kIGe: case S::Op::kIEq: case S::Op::kINe:
            case S::Op::kULt: case S::Op::kUGe: {
                VOp cmp = VOp::kCmpLtF;
                switch (ins.op) {
                    case S::Op::kSlt: cmp = VOp::kCmpLtF; break;
                    case S::Op::kSeq: cmp = VOp::kCmpEqF; break;
                    case S::Op::kSle: cmp = VOp::kCmpLeF; break;
                    case S::Op::kSgt: cmp = VOp::kCmpGtF; break;
                    case S::Op::kSne: cmp = VOp::kCmpNeqF; break;
                    case S::Op::kSge: cmp = VOp::kCmpGeF; break;
                    case S::Op::kILt: cmp = VOp::kCmpLtI; break;
                    case S::Op::kIEq: cmp = VOp::kCmpEqI; break;
                    case S::Op::kINe: cmp = VOp::kCmpNeI; break;
                    case S::Op::kIGe: cmp = VOp::kCmpGeI; break;
                    case S::Op::kULt: cmp = VOp::kCmpLtU; break;
                    default:          cmp = VOp::kCmpGeU; break;
                }
                const Opd cnd = R(vreg(Rc::kS, 2, 2));
                valu(cmp, cnd, a, b);
                valu(VOp::kCndmask, D, H(kInl0), H(193u), cnd); // -1 = true
                break;
            }
            case S::Op::kIAdd: valu(VOp::kAddI, D, a, b); break;
            case S::Op::kISub: valu(VOp::kSubI, D, a, b); break;
            case S::Op::kIMul: valu(VOp::kMulLoU, D, a, b); break;
            case S::Op::kIMin: valu(VOp::kMinI, D, a, b); break;
            case S::Op::kIMax: valu(VOp::kMaxI, D, a, b); break;
            case S::Op::kUMin: valu(VOp::kMinU, D, a, b); break;
            case S::Op::kUMax: valu(VOp::kMaxU, D, a, b); break;
            case S::Op::kShl:  valu(VOp::kLshlrev, D, b, vgpr(a)); break;
            case S::Op::kIShr: valu(VOp::kAshrrev, D, b, vgpr(a)); break;
            case S::Op::kUShr: valu(VOp::kLshrrev, D, b, vgpr(a)); break;
            case S::Op::kAnd:  valu(VOp::kAnd, D, a, b); break;
            case S::Op::kOr:   valu(VOp::kOr, D, a, b); break;
            case S::Op::kXor:  valu(VOp::kXor, D, a, b); break;
            case S::Op::kINeg: valu(VOp::kSubI, D, H(kInl0), vgpr(a)); break;
            case S::Op::kVoteAny: { // the lanes of exec with a != 0, as a uniform bool from either half of the mask
                const Opd cnd = R(vreg(Rc::kS, 2, 2)), m = R(vreg(Rc::kS, 2, 2)), lo = R(vreg(Rc::kS, 2, 2)),
                          hi = R(vreg(Rc::kS, 2, 2)), any = R(vreg(Rc::kS, 2, 2));
                valu(VOp::kCmpNeU, cnd, a, vgpr(H(kInl0)));
                sop2(kSAndB64, m, cnd, H(kExec));
                valu(VOp::kCmpNeU, lo, R(m.v, 0), vgpr(H(kInl0)));
                valu(VOp::kCmpNeU, hi, R(m.v, 1), vgpr(H(kInl0)));
                sop2(kSOrB64, any, lo, hi);
                valu(VOp::kCndmask, D, H(kInl0), H(193u), any);
                break;
            }
            case S::Op::kIAbs: {
                const Opd n = tv();
                valu(VOp::kSubI, n, H(kInl0), vgpr(a));
                valu(VOp::kMaxI, D, a, n);
                break;
            }
            case S::Op::kNot: valu(VOp::kNot, D, a); break;
            case S::Op::kI2F: valu(VOp::kCvtF32I32, D, a, {}, {}, sat); break;
            case S::Op::kU2F: valu(VOp::kCvtF32U32, D, a, {}, {}, sat); break;
            case S::Op::kF2I: valu(VOp::kCvtI32F32, D, a); break;
            case S::Op::kF2U: valu(VOp::kCvtU32F32, D, a); break;
            case S::Op::kIDiv:
            case S::Op::kUDiv:
            case S::Op::kIMod:
            case S::Op::kUMod: {
                const bool sgn = ins.op == S::Op::kIDiv || ins.op == S::Op::kIMod;
                const bool mod = ins.op == S::Op::kIMod || ins.op == S::Op::kUMod;
                const Opd va = vgpr(a), vb = vgpr(b);
                Opd ua = va, ub = vb;
                if (sgn) {
                    const Opd na = tv(), nb = tv();
                    ua = tv(), ub = tv();
                    valu(VOp::kSubI, na, H(kInl0), va);
                    valu(VOp::kMaxI, ua, va, na);
                    valu(VOp::kSubI, nb, H(kInl0), vb);
                    valu(VOp::kMaxI, ub, vb, nb);
                }
                // q = u32(f32(ua) * rcp(f32(ub))), refined by one step down and one up
                const Opd fb = tv(), rb = tv(), fa = tv(), qa = tv(), q0 = tv();
                valu(VOp::kCvtF32U32, fb, ub);
                valu(VOp::kRcp, rb, fb);
                valu(VOp::kCvtF32U32, fa, ua);
                valu(VOp::kMulF, qa, fa, rb);
                valu(VOp::kCvtU32F32, q0, qa);
                const Opd p0 = tv(), c1 = R(vreg(Rc::kS, 2, 2)), qm = tv(), q1 = tv(), pm = tv(), p1 = tv();
                valu(VOp::kMulLoU, p0, q0, ub);
                valu(VOp::kCmpGtU, c1, p0, ua);
                valu(VOp::kSubrevI, qm, H(129u), q0); // q - 1
                valu(VOp::kCndmask, q1, q0, qm, c1);
                valu(VOp::kSubI, pm, p0, ub);
                valu(VOp::kCndmask, p1, p0, pm, c1);
                const Opd r0 = tv(), c2 = R(vreg(Rc::kS, 2, 2)), qp = tv(), q2 = tv(), rm = tv(), r1 = tv();
                valu(VOp::kSubI, r0, ua, p1);
                valu(VOp::kCmpGeU, c2, r0, ub);
                valu(VOp::kAddI, qp, H(129u), q1);
                valu(VOp::kCndmask, q2, q1, qp, c2);
                valu(VOp::kSubI, rm, r0, ub);
                valu(VOp::kCndmask, r1, r0, rm, c2);
                Opd res = mod ? r1 : q2;
                if (sgn) { // negative when the dividend (mod) or the operand signs differ (div)
                    Opd sgnv = va;
                    if (!mod) {
                        sgnv = tv();
                        valu(VOp::kXor, sgnv, va, vb);
                    }
                    const Opd c3 = R(vreg(Rc::kS, 2, 2)), nr = tv(), sr = tv();
                    valu(VOp::kCmpLtI, c3, sgnv, H(kInl0));
                    valu(VOp::kSubI, nr, H(kInl0), res);
                    valu(VOp::kCndmask, sr, res, nr, c3);
                    res = sr;
                }
                const Opd cz = R(vreg(Rc::kS, 2, 2)); // x / 0 = 0
                valu(VOp::kCmpEqU, cz, H(kInl0), vb);
                valu(VOp::kCndmask, D, res, H(kInl0), cz);
                break;
            }
            default:
                return false;
        }
    }
    commit_dst(d);
    return ok;
}

// IMAGE_SAMPLE*_O address dword: 6-bit texel offsets at bits 0, 8 and 16 (GCN3 ISA, MIMG address order)
constexpr uint32_t mimg_offsets(const int8_t* o) {
    return (o[0] & 0x3Fu) | (o[1] & 0x3Fu) << 8 | (o[2] & 0x3Fu) << 16;
}
constexpr uint16_t kMimgO = 0x10u; // opcode distance of the _O forms


// Coordinates c (s0 components) for the MIMG address: the layer rounded half to even (GFX6-8 truncate it), cube
// directions as face coordinates in [1, 2] and face + 8 * layer, the layer clamped first as the hardware clamps the
// sum (ac_nir_lower_tex_coords). With d (ddx.xyz, ddy.xyz) cube derivatives become face ones in d[0..1], d[3..4].
void Cg::tex_coords(const TexGeom& g, Opd* c, bool round, Opd* d) {
    if (g.layer != kNoComp && (round || g.cube)) {
        Opd l = c[static_cast<uint8_t>(g.layer)];
        if (g.cube) {
            const Opd t = tv();
            valu(VOp::kMaxF, t, H(kInl0), l);
            l = t;
        }
        if (round) {
            const Opd t = tv();
            valu(VOp::kRndne, t, l);
            l = t;
        }
        c[static_cast<uint8_t>(g.layer)] = l;
    }
    if (!g.cube) return;
    const Opd x = c[0], y = c[1], z = c[2];
    const Opd sc = tv(), tc = tv(), ma = tv(), id = tv(), rma = tv(), fx = tv(), fy = tv();
    Opd fz = tv();
    valu(VOp::kCubesc, sc, x, y, z);
    valu(VOp::kCubetc, tc, x, y, z);
    valu(VOp::kCubema, ma, x, y, z);
    valu(VOp::kCubeid, id, x, y, z);
    Opd am = ma;
    am.mods = kAbs;
    valu(VOp::kRcp, rma, am);
    valu(VOp::kMadak, fx, sc, rma, {}, false, f32_bits(1.5f));
    valu(VOp::kMadak, fy, tc, rma, {}, false, f32_bits(1.5f));
    if (d) cube_derivs(sc, tc, ma, id, rma, d);
    if (g.layer != kNoComp) valu(VOp::kMadmk, fz, vgpr(c[static_cast<uint8_t>(g.layer)]), id, {}, false, f32_bits(8.0f));
    else fz = id;
    c[0] = fx, c[1] = fy, c[2] = fz;
}

// Derivatives of the face coordinates sc / |ma|, tc / |ma| from those of the direction: the major axis and face
// coordinate components of face id with their signs (2 ma from v_cubema), then d(sc / ma) = (dsc - sc dma / ma) / ma
void Cg::cube_derivs(Opd sc, Opd tc, Opd ma, Opd id, Opd rma, Opd* d) {
    auto mask = [&](VOp cmp, Opd a, Opd b) {
        const Opd m = R(vreg(Rc::kS, 2, 2));
        valu(cmp, m, a, b);
        return m;
    };
    const Opd scn = tv(), tcn = tv(), half = tv(), axis = tv(), sgn = tv(), ssc0 = tv(), ssc = tv(), stc = tv();
    const Opd sma0 = tv(), sma = tv();
    valu(VOp::kMulF, scn, sc, rma);
    valu(VOp::kMulF, tcn, tc, rma);
    valu(VOp::kMulF, half, id, H(240u)); // 0.5: axis 0 x, 1 y, 2 z, odd ids the negative faces
    valu(VOp::kTrunc, axis, half);
    const Opd mz = mask(VOp::kCmpGeF, axis, H(244u)), my = mask(VOp::kCmpEqF, axis, H(kInlF1));
    const Opd mnx = mask(VOp::kCmpGeF, axis, H(kInlF1)), mneg = mask(VOp::kCmpNeqF, axis, half);
    const Opd mpos = mask(VOp::kCmpGeF, ma, H(kInl0));
    Opd nsgn = sgn;
    nsgn.mods = kNeg;
    valu(VOp::kCndmask, sgn, H(243u), H(kInlF1), mpos); // sign of ma
    valu(VOp::kCndmask, ssc0, nsgn, sgn, mz);
    valu(VOp::kCndmask, ssc, ssc0, H(kInlF1), my);
    valu(VOp::kCndmask, stc, H(243u), sgn, my);
    valu(VOp::kCndmask, sma0, H(245u), H(244u), mpos); // 2 sgn, -2 on negative faces
    valu(VOp::kCndmask, sma, sma0, H(245u), mneg);
    for (uint8_t i = 0; i < 2; ++i) {
        Opd* v = d + 3 * i;
        const Opd ssel = tv(), tsel = tv(), xy = tv(), msel = tv(), dsc = tv(), dtc = tv(), dma = tv(), dmr = tv();
        Opd ps = tv(), pt = tv();
        valu(VOp::kCndmask, ssel, v[2], v[0], mnx);
        valu(VOp::kCndmask, tsel, v[1], v[2], my);
        valu(VOp::kCndmask, xy, v[0], v[1], my);
        valu(VOp::kCndmask, msel, xy, v[2], mz);
        valu(VOp::kMulF, dsc, ssel, ssc);
        valu(VOp::kMulF, dtc, tsel, stc);
        valu(VOp::kMulF, dma, msel, sma);
        valu(VOp::kMulF, dmr, dma, rma);
        valu(VOp::kMulF, ps, dmr, scn);
        valu(VOp::kMulF, pt, dmr, tcn);
        ps.mods = pt.mods = kNeg;
        const Opd fx = tv(), fy = tv();
        valu(VOp::kMadF, fx, dsc, rma, ps);
        valu(VOp::kMadF, fy, dtc, rma, pt);
        v[0] = fx, v[1] = fy;
    }
}

// Appends the coordinates and the slice of arrays (cubes carry it in the third face coordinate)
uint8_t Cg::tex_addr(const TexGeom& g, const Opd* c, Opd* slot, uint8_t n) {
    for (uint8_t k = 0; k < g.dims; ++k) slot[n++] = c[k];
    if (g.layer != kNoComp && !g.cube) slot[n++] = c[static_cast<uint8_t>(g.layer)];
    return n;
}

// TEX / TXP / TXL / TXB: the MIMG address is (offsets, bias, reference, coordinates, slice, lod) as ACO orders it
bool Cg::emit_sample(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target);
    const bool txp = ins.op == S::Op::kTxp, txl = ins.op == S::Op::kTxl, txb = ins.op == S::Op::kTxb;
    if (!g.ok || ins.unit >= kGcnTexUnits || (txp && g.da()) || (g.ref == kRefS1 && !txl && !txb)) return false;
    Opd c[4], s1[2];
    for (uint8_t k = 0; k < 4; ++k) c[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    if (txl || txb || g.ref == kRefS1)
        for (uint8_t k = 0; k < 2; ++k) s1[k] = fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, k), false);
    if (!ok || !plan_dst(ins.dst)) return false;
    if (txp) {
        const Opd r = tv();
        valu(VOp::kRcp, r, c[3]);
        for (uint8_t k = 0; k < 3; ++k)
            if (k < g.dims || k == g.ref) {
                const Opd t = tv();
                valu(VOp::kMulF, t, c[k], r);
                c[k] = t;
            }
    }
    tex_coords(g, c, true);
    Opd slot[8];
    uint8_t n = 0;
    const bool offs = S::has_tex_offset(ins);
    if (offs) slot[n++] = vgpr(L(mimg_offsets(ins.offset)));
    if (txb) slot[n++] = s1[0];
    if (g.ref != kNoComp) slot[n++] = g.ref == kRefS1 ? s1[1] : c[static_cast<uint8_t>(g.ref)];
    n = tex_addr(g, c, slot, n);
    if (txl) slot[n++] = s1[0];
    const bool sh = g.ref != kNoComp;
    // IMAGE_SAMPLE{,_C}{,_L,_B,_LZ}: vertex and compute stages have no derivatives and sample level 0
    const uint16_t op = txl ? (sh ? 0x2Cu : 0x24u) : txb ? (sh ? 0x2Du : 0x25u) : !fs ? (sh ? 0x2Fu : 0x27u)
                                                                                    : (sh ? 0x28u : 0x20u);
    const Opd addr = collect(slot, n);
    Opd t, s;
    tex_desc(ins.unit, true, t, s);
    const Opd res = mimg(offs ? op + kMimgO : op, addr, t, s, 0xF, mimg_fl(g));
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), ins.dst.sat);
    commit_dst(ins.dst);
    return ok;
}

// TXF: IMAGE_LOAD_MIP (coordinates, layer, lod) or IMAGE_LOAD without a lod. Multisampled targets: IMAGE_LOAD
// with the sample (fragment) index last, which addresses the samples directly without FMASK
bool Cg::emit_fetch(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target, true);
    if (!g.ok || g.cube || g.ref != kNoComp || ins.unit >= kGcnTexUnits) return false;
    const uint8_t nc = static_cast<uint8_t>(g.dims + (g.layer != kNoComp ? 1u : 0u));
    Opd slot[5];
    for (uint8_t k = 0; k < nc; ++k) slot[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    for (uint8_t k = 0; k < g.dims; ++k) // IMAGE_LOAD has no offset form
        if (ins.offset[k]) {
            const Opd t = tv();
            valu(VOp::kAddI, t, H(inline_int(ins.offset[k])), vgpr(slot[k]));
            slot[k] = t;
        }
    const bool ms = S::is_ms(ins.target);
    const bool lod = !ms && ins.src[1].file != S::File::kNone;
    if (ms && ins.src[1].file == S::File::kNone) return false;
    uint8_t n = nc;
    if (lod || ms) slot[n++] = fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 0), false);
    if (!ok || !plan_dst(ins.dst, Haz::kNone)) return false;
    if (ins.target == S::TexTarget::kBuffer) { // typed load by index: 0 past NUM_RECORDS
        const Opd res = R(vreg(Rc::kV, 4, 1));
        mubuf(kBufLoadFmt4, res, vgpr(slot[0]), texbuf_desc(ins.unit), H(kInl0), 0, kFIdxen);
        wait_vm();
        for (uint8_t k = 0; k < 4; ++k)
            if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), false);
        commit_dst(ins.dst);
        return ok;
    }
    const Opd addr = collect(slot, n);
    Opd t, s;
    tex_desc(ins.unit, false, t, s);
    const Opd res = mimg(lod ? 1u : 0u, addr, t, {}, 0xF, static_cast<uint16_t>(kFUnorm | (g.da() ? kFDa : 0)));
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), false);
    commit_dst(ins.dst);
    return ok;
}

// TXS from the T# fields as Mesa ac_nir_lower_resinfo computes it on GFX6-8: sizes of BASE_LEVEL + lod, layers
// LAST_ARRAY - BASE_ARRAY + 1 (cube arrays in cubes), levels LAST_LEVEL - BASE_LEVEL + 1
bool Cg::emit_size(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target, true);
    if (!g.ok || ins.unit >= kGcnTexUnits) return false;
    const Opd lod = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, 0), false);
    if (!ok || !plan_dst(ins.dst)) return false;
    if (ins.target == S::TexTarget::kBuffer) { // elements: V# NUM_RECORDS
        const Opd v = texbuf_desc(ins.unit);
        const Opd res[4] = {R(v.v, 2), H(kInl0), H(kInl0), H(kInl0)};
        for (uint8_t k = 0; k < 4; ++k)
            if ((ins.dst.mask >> k) & 1u) write(k, res[k], false);
        commit_dst(ins.dst);
        return ok;
    }
    Opd t, s;
    tex_desc(ins.unit, false, t, s);
    auto w = [&](uint8_t k) { return R(t.v, k); };
    auto ic = [](uint32_t v) { return H(128u + v); };
    const Opd base = tv(), lvl = tv();
    valu(VOp::kBfeU, base, w(3), ic(12), ic(4)); // BASE_LEVEL
    valu(VOp::kAddI, lvl, lod, base);
    auto minified = [&](Opd word, uint32_t off, uint32_t bits) {
        const Opd a = tv(), b = tv(), c = tv(), r = tv();
        valu(VOp::kBfeU, a, word, ic(off), ic(bits));
        valu(VOp::kAddI, b, ic(1), a);
        valu(VOp::kLshrrev, c, lvl, b);
        valu(VOp::kMaxU, r, ic(1), c);
        return r;
    };
    Opd res[4] = {minified(w(2), 0, 14), ic(0), ic(0), {}};
    if (g.dims >= 2u) res[1] = minified(w(2), 14, 14);
    if (ins.target == S::TexTarget::k3D) res[2] = minified(w(4), 0, 13);
    if (g.layer != kNoComp) {
        const Opd la = tv(), fa = tv(), df = tv(), l = tv();
        valu(VOp::kBfeU, la, w(5), ic(13), ic(13));
        valu(VOp::kBfeU, fa, w(5), ic(0), ic(13));
        valu(VOp::kSubI, df, la, fa);
        valu(VOp::kAddI, l, ic(1), df);
        Opd layers = l;
        if (g.cube) { // faces / 6 = mulhi(faces, 0xAAAAAAAB) >> 2
            const Opd hi = tv(), q = tv();
            valu(VOp::kMulHiU, hi, l, vgpr(L(0xAAAAAAABu)));
            valu(VOp::kLshrrev, q, ic(2), hi);
            layers = q;
        }
        res[g.dims == 1u ? 1 : 2] = layers; // 1D arrays report layers in y
    }
    const Opd ll = tv(), bl = tv(), df = tv(), n = tv();
    valu(VOp::kBfeU, ll, w(3), ic(16), ic(4)); // LAST_LEVEL
    valu(VOp::kBfeU, bl, w(3), ic(12), ic(4));
    valu(VOp::kSubI, df, ll, bl);
    valu(VOp::kAddI, n, ic(1), df);
    res[3] = n;
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, res[k], false);
    commit_dst(ins.dst);
    return ok;
}

// IMAGE_GATHER4_LZ / _C_LZ{,_O} (base level, dmask selects the component) and IMAGE_GET_LOD (aco_opcodes.py) with
// the coordinates of emit_sample; gathers take 2D and cube targets, LOD queries ignore the layer and the reference.
// GFX6-8 gather integer texels from the footprint half a texel up and right: the coordinates move back; cube
// maps of 8_8_8_8 texels gather them as USCALED / SSCALED, converted back (ACO tg4_integer_workarounds)
bool Cg::emit_gather_lod(const S::Inst& ins) {
    const bool gather = ins.op == S::Op::kTg4;
    const TexGeom g = tex_geom(ins.target);
    if (!g.ok || ins.target == S::TexTarget::kBuffer || ins.unit >= kGcnTexUnits) return false;
    bool integer = false, sint = false;
    if (gather) {
        if (g.dims != 2u && !g.cube) return false;
        for (const S::Sampler& sp : ir.samplers)
            if (sp.unit == ins.unit) integer = sp.ret != S::TexRet::kFloat, sint = sp.ret == S::TexRet::kInt;
    } else if (!fs) {
        return false;
    }
    const bool sh = gather && g.ref != kNoComp;
    Opd c[4], ref;
    for (uint8_t k = 0; k < 4; ++k) c[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    if (sh) ref = g.ref == kRefS1 ? fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 1), false) : c[static_cast<uint8_t>(g.ref)];
    uint8_t dmask = 0x1;
    if (gather && !sh) {
        if (ins.src[1].file != S::File::kImm) return false;
        dmask = static_cast<uint8_t>(1u << (ir.imm[ins.src[1].index * 4u + S::swz_comp(ins.src[1].swizzle, 0)] & 3u));
    }
    if (!ok || !plan_dst(ins.dst, Haz::kNone)) return false;
    tex_coords(g, c, gather);
    Opd t, s;
    tex_desc(ins.unit, true, t, s);
    auto ic = [](uint32_t v) { return H(128u + v); };
    Opd scaled; // integer cube gather of 8_8_8_8 texels
    if (integer && g.cube) {
        const Opd df = tv(), a = tv(), o = tv(), w1 = tv();
        scaled = R(vreg(Rc::kS, 2, 2));
        valu(VOp::kBfeU, df, R(t.v, 1), ic(20), ic(6)); // DATA_FORMAT
        valu(VOp::kCmpEqU, scaled, ic(kGcnImgFmt8_8_8_8), df);
        valu(VOp::kAnd, a, L(~(0xFu << 26)), R(t.v, 1));
        valu(VOp::kOr, o, L((sint ? 3u : 2u) << 26), a); // NUM_FORMAT SSCALED / USCALED
        valu(VOp::kCndmask, w1, R(t.v, 1), o, scaled);
        const Opd t2 = R(vreg(Rc::kS, 8, 4));
        for (uint8_t k = 0; k < 8; ++k) copy(R(t2.v, k), k == 1 ? w1 : R(t.v, k));
        t = t2;
    }
    if (integer) {
        Opd half[2] = {H(241u), H(241u)}; // -0.5 texels of rectangles and unnormalized samplers
        if (!g.rect) {
            // -0.5 / size of the base level (T# WIDTH, HEIGHT minified by BASE_LEVEL)
            const Opd base = tv(), unrm = tv(), un = R(vreg(Rc::kS, 2, 2));
            valu(VOp::kBfeU, base, R(t.v, 3), ic(12), ic(4));
            valu(VOp::kBfeU, unrm, R(s.v, 0), ic(15), ic(1)); // FORCE_UNNORMALIZED
            valu(VOp::kCmpNeU, un, H(kInl0), unrm);
            for (uint8_t k = 0; k < 2; ++k) {
                const Opd a = tv(), b = tv(), sh = tv(), sz = tv(), f = tv(), r = tv(), h = tv(), sel = tv();
                valu(VOp::kBfeU, a, R(t.v, 2), ic(14u * k), ic(14));
                valu(VOp::kAddI, b, ic(1), a);
                valu(VOp::kLshrrev, sh, base, b);
                valu(VOp::kMaxU, sz, ic(1), sh);
                valu(VOp::kCvtF32U32, f, sz);
                valu(VOp::kRcp, r, f);
                valu(VOp::kMulF, h, H(241u), r);
                valu(VOp::kCndmask, sel, h, H(241u), un);
                half[k] = sel;
            }
        }
        for (uint8_t k = 0; k < 2; ++k) {
            const Opd m = tv();
            valu(VOp::kAddF, m, c[k], half[k]);
            c[k] = m;
        }
    }
    Opd slot[6];
    uint8_t n = 0;
    const bool offs = S::has_tex_offset(ins);
    if (offs) slot[n++] = vgpr(L(mimg_offsets(ins.offset)));
    if (sh) slot[n++] = ref;
    n = tex_addr(g, c, slot, n);
    const Opd addr = collect(slot, n);
    const uint16_t op = static_cast<uint16_t>((!gather ? 0x60u : sh ? 0x4Fu : 0x47u) + (offs ? kMimgO : 0u));
    const Opd res = mimg(op, addr, t, s, gather ? dmask : 0x3, mimg_fl(g), gather);
    for (uint8_t k = 0; k < 4; ++k) {
        if (!((ins.dst.mask >> k) & 1u)) continue;
        Opd r = (!gather && k >= 2) ? H(kInl0) : R(res.v, k);
        if (scaled.k != Opd::kNo) {
            const Opd cv = tv(), sel = tv();
            valu(sint ? VOp::kCvtI32F32 : VOp::kCvtU32F32, cv, r);
            valu(VOp::kCndmask, sel, r, cv, scaled);
            r = sel;
        }
        write(k, r, ins.dst.sat);
    }
    commit_dst(ins.dst);
    return ok;
}

// TXD: IMAGE_SAMPLE_D / _C_D{,_O} (offsets, reference, ddx, ddy, coordinates, slice); cube derivatives projected
// onto the face. The shadow cube array keeps its reference in s1.y, where TXD has ddx: GLSL has no such textureGrad.
bool Cg::emit_txd(const S::Inst& ins) {
    const TexGeom g = tex_geom(ins.target);
    if (!g.ok || ins.target == S::TexTarget::kBuffer || g.ref == kRefS1 || ins.unit >= kGcnTexUnits) return false;
    const uint8_t nd = g.cube ? 3u : g.dims;
    Opd c[4], d[6];
    for (uint8_t k = 0; k < 4; ++k) c[k] = fetch(ins.src[0], S::swz_comp(ins.src[0].swizzle, k), false);
    for (uint8_t k = 0; k < nd; ++k) {
        d[k] = fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, k), false);
        d[3 + k] = fetch(ins.src[2], S::swz_comp(ins.src[2].swizzle, k), false);
    }
    if (!ok || !plan_dst(ins.dst, Haz::kNone)) return false;
    tex_coords(g, c, true, g.cube ? d : nullptr);
    const uint8_t na = g.cube ? 2u : g.dims;
    Opd slot[12];
    uint8_t n = 0;
    const bool offs = S::has_tex_offset(ins);
    if (offs) slot[n++] = vgpr(L(mimg_offsets(ins.offset)));
    if (g.ref != kNoComp) slot[n++] = c[static_cast<uint8_t>(g.ref)];
    for (uint8_t k = 0; k < na; ++k) slot[n++] = d[k];
    for (uint8_t k = 0; k < na; ++k) slot[n++] = d[3 + k];
    n = tex_addr(g, c, slot, n);
    const Opd addr = collect(slot, n);
    Opd t, s;
    tex_desc(ins.unit, true, t, s);
    const uint16_t op = g.ref != kNoComp ? 0x2Au : 0x22u;
    const Opd res = mimg(offs ? op + kMimgO : op, addr, t, s, 0xF, mimg_fl(g));
    for (uint8_t k = 0; k < 4; ++k)
        if ((ins.dst.mask >> k) & 1u) write(k, R(res.v, k), ins.dst.sat);
    commit_dst(ins.dst);
    return ok;
}

// InterpC / InterpS / InterpO: the input's parameter at the centroid barycentrics, or at the center ones moved by
// their quad differences times the offset (Mesa's interp_at_offset); sample positions from opts.samples
bool Cg::emit_interp(const S::Inst& ins) {
    const S::Dst& d = ins.dst;
    const S::Src& s = ins.src[0];
    if (!fs || s.file != S::File::kInput || s.index >= in_param.size()) return false;
    const S::Io& io = ir.inputs[s.index];
    const int32_t p = in_param[s.index];
    const bool own = p < 0 || io.interp == S::Interp::kFlat || (ins.op == S::Op::kInterpS && opts.samples <= 1u);
    const uint8_t lin = io.interp == S::Interp::kNoPerspective ? 1u : 0u;
    Opd bi, bj;
    if (!own && ins.op == S::Op::kInterpC) {
        bi = R(ij[lin][2][0]), bj = R(ij[lin][2][1]);
    } else if (!own) {
        Opd ox = tv(), oy = tv();
        if (ins.op == S::Op::kInterpO) { // FragCoord axes to the raster's: y scales with pipe::coord_rows
            copy(ox, plain(fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 0), true)));
            valu(VOp::kMulF, oy, R(r_yscale), plain(fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 1), true)));
        } else { // standard locations in 4-bit sixteenths, sample k in bits 4k..4k+3
            if (opts.samples > 8u) return false;
            const float (*pos)[2] = gpu::pipe::sample_positions(opts.samples);
            uint32_t nib[2] = {};
            for (uint32_t k = 0; k < opts.samples; ++k)
                for (uint32_t a = 0; a < 2; ++a) nib[a] |= (static_cast<uint32_t>(pos[k][a] * 16.0f) & 15u) << (k * 4u);
            const Opd sid = tv(), sh = tv();
            valu(VOp::kAnd, sid, L(opts.samples - 1u), plain(fetch(ins.src[1], S::swz_comp(ins.src[1].swizzle, 0), false)));
            valu(VOp::kLshlrev, sh, H(128u + 2u), sid);
            for (uint32_t a = 0; a < 2; ++a) {
                const Opd n = tv(), f = tv(), sx = tv();
                valu(VOp::kBfeU, n, L(nib[a]), sh, H(128u + 4u));
                valu(VOp::kCvtF32U32, f, n);
                valu(VOp::kMulF, sx, L(0x3D800000u), f); // / 16
                valu(VOp::kAddF, a ? oy : ox, L(0xBF000000u), sx); // - 0.5
            }
        }
        bi = tv(), bj = tv();
        for (uint32_t k = 0; k < 2; ++k) {
            const Opd c = R(ij[lin][1][k]), gx = tv(), gy = tv(), t = tv();
            quad_diff(gx, c, true, false);
            quad_diff(gy, c, false, false);
            valu(VOp::kMadF, t, gx, ox, c);
            valu(VOp::kMadF, k ? bj : bi, gy, oy, t);
        }
    }
    for (uint8_t c = 0; c < 5; ++c) comp_first[c] = static_cast<uint32_t>(src_regs.size());
    if (!ok || !plan_dst(d, Haz::kNone)) return false;
    for (uint8_t c = 0; c < 4; ++c) {
        if (!((d.mask >> c) & 1u)) continue;
        const uint8_t ch = S::swz_comp(s.swizzle, c);
        if (own) {
            write(c, R(io_reg(in_vr, s.index, ch)), d.sat);
            continue;
        }
        const Opd v = tv();
        intrp(v, static_cast<uint32_t>(p), ch, bi, bj);
        if (r_face != kNone && io.sem == S::Sem::kColor) { // two-sided: the back colour in the next parameter
            const Opd b = tv(), f = tv(), front = R(vreg(Rc::kS, 2, 2));
            intrp(b, static_cast<uint32_t>(p) + 1u, ch, bi, bj);
            valu(VOp::kCmpLtF, front, H(kInl0), R(r_face));
            valu(VOp::kCndmask, f, b, v, front);
            write(c, f, d.sat);
            continue;
        }
        write(c, v, d.sat);
    }
    commit_dst(d);
    return ok;
}

bool Cg::emit_inst(const S::Inst& ins) {
    if (!emit_inst1(ins)) return false;
    if (tcs) {
        S::Dst d = ins.dst;
        if (S::double_result(ins.op)) d.mask = S::double_words(d.mask);
        tcs_mirror(d);
    }
    return ok;
}

// Doubles (class kD): the words of each double of a source copied into a VGPR pair, neg and abs as VOP3 modifiers;
// double results written back word by word, 32-bit ones as component k for double k (to scratch for relative ones)
bool Cg::emit_double(const S::Inst& ins) {
    const S::Op op = ins.op;
    const uint8_t ns = S::op_info(op).srcs;
    const bool dsrc = S::double_sources(op), dres = S::double_result(op);
    const S::Dst& d = ins.dst;
    if (d.mask & ~3u) return false;
    Opd src[2][3];
    for (uint8_t k = 0; k < 2; ++k) {
        if (!(d.mask >> k & 1u)) continue;
        for (uint8_t i = 0; i < ns; ++i) {
            const S::Src& s = ins.src[i];
            if (!dsrc) { // 32-bit operand: component k
                src[k][i] = vgpr(fetch(s, S::swz_comp(s.swizzle, k), false));
                continue;
            }
            const uint8_t sw = S::double_swizzle(s.swizzle);
            const Opd p = R(vreg(Rc::kV, 2, 1));
            copy(R(p.v, 0), fetch(s, S::swz_comp(sw, 2 * k), false));
            copy(R(p.v, 1), fetch(s, S::swz_comp(sw, 2 * k + 1), false));
            src[k][i] = p;
            src[k][i].mods = static_cast<uint8_t>((s.abs ? kAbs : 0) | (s.neg ? kNeg : 0));
        }
    }
    S::Dst wd = d;
    if (dres) wd.mask = S::double_words(d.mask);
    for (uint8_t c = 0; c < 5; ++c) comp_first[c] = static_cast<uint32_t>(src_regs.size());
    if (!ok || !plan_dst(wd, Haz::kNone)) return false;
    const bool sat = d.sat && dres;
    Opd res[2];
    for (uint8_t k = 0; k < 2; ++k) {
        if (!(d.mask >> k & 1u)) continue;
        const Opd a = src[k][0], b = src[k][1], e = src[k][2];
        const Opd r = res[k] = dres ? R(vreg(Rc::kV, 2, 1)) : tv();
        auto cmp = [&](VOp v) {
            const Opd cnd = R(vreg(Rc::kS, 2, 2));
            valu(v, cnd, a, b);
            valu(VOp::kCndmask, r, H(kInl0), H(193u), cnd); // -1 = true
        };
        switch (op) {
            case S::Op::kDAdd: valu(VOp::kAddF64, r, a, b, {}, sat); break;
            case S::Op::kDMul: valu(VOp::kMulF64, r, a, b, {}, sat); break;
            case S::Op::kDMad:
            case S::Op::kDFma: valu(VOp::kFmaF64, r, a, b, e, sat); break;
            case S::Op::kDMin: valu(VOp::kMinF64, r, a, b, {}, sat); break;
            case S::Op::kDMax: valu(VOp::kMaxF64, r, a, b, {}, sat); break;
            case S::Op::kDFloor: valu(VOp::kFloorF64, r, a, {}, {}, sat); break;
            case S::Op::kDCeil: valu(VOp::kCeilF64, r, a, {}, {}, sat); break;
            case S::Op::kDTrunc: valu(VOp::kTruncF64, r, a, {}, {}, sat); break;
            case S::Op::kDRound: valu(VOp::kRndneF64, r, a, {}, {}, sat); break;
            case S::Op::kF2D: valu(VOp::kCvtF64F32, r, a, {}, {}, sat); break;
            case S::Op::kI2D: valu(VOp::kCvtF64I32, r, a, {}, {}, sat); break;
            case S::Op::kU2D: valu(VOp::kCvtF64U32, r, a, {}, {}, sat); break;
            case S::Op::kD2F: valu(VOp::kCvtF32F64, r, a); break;
            case S::Op::kD2I: valu(VOp::kCvtI32F64, r, a); break;
            case S::Op::kD2U: valu(VOp::kCvtU32F64, r, a); break;
            case S::Op::kDLt: cmp(VOp::kCmpLtF64); break;
            case S::Op::kDGe: cmp(VOp::kCmpGeF64); break;
            case S::Op::kDEq: cmp(VOp::kCmpEqF64); break;
            case S::Op::kDNe: cmp(VOp::kCmpNeqF64); break;
            default: return false; // lowered before (lower_doubles)
        }
    }
    for (uint8_t k = 0; k < 2; ++k) { // after all sources were read
        if (!(d.mask >> k & 1u)) continue;
        if (dres) write(static_cast<uint8_t>(2 * k), R(res[k].v, 0), false), write(static_cast<uint8_t>(2 * k + 1), R(res[k].v, 1), false);
        else write(k, res[k], false);
    }
    commit_dst(wd);
    return ok;
}
bool Cg::emit_inst1(const S::Inst& ins) {
    begin_inst();
    if (S::is_interp(ins.op)) return emit_interp(ins);
    if (S::is_double(ins.op)) return emit_double(ins);
    // texel offsets only on the ops and axes taking them: none for cubes, TXP and LOD queries
    if (S::has_tex_offset(ins)) {
        const S::Op o = ins.op;
        const bool op_ok =
            o == S::Op::kTex || o == S::Op::kTxb || o == S::Op::kTxl || o == S::Op::kTxd || o == S::Op::kTxf || o == S::Op::kTg4;
        for (uint8_t k = 0; k < 3; ++k)
            if (ins.offset[k] && (!op_ok || k >= S::offset_axes(ins.target) || ins.offset[k] < S::kMinTexelOffset ||
                                  ins.offset[k] > S::kMaxTexelOffset))
                return false;
    }
    switch (ins.op) {
        case S::Op::kNop:
            return true;
        case S::Op::kTex:
        case S::Op::kTxp:
        case S::Op::kTxl:
        case S::Op::kTxb:
            return emit_sample(ins);
        case S::Op::kTxf:
            return emit_fetch(ins);
        case S::Op::kTxs:
            return emit_size(ins);
        case S::Op::kTg4:
        case S::Op::kLodq:
            return emit_gather_lod(ins);
        case S::Op::kTxd:
            return emit_txd(ins);
        case S::Op::kIf: case S::Op::kElse: case S::Op::kEndIf: case S::Op::kLoop: case S::Op::kEndLoop:
        case S::Op::kBreak: case S::Op::kCont: case S::Op::kRet: case S::Op::kKill:
            return emit_cf(ins);
        case S::Op::kLdG: case S::Op::kStG: case S::Op::kAtomG: case S::Op::kLdS: case S::Op::kStS:
        case S::Op::kAtomS: case S::Op::kBarrier: case S::Op::kMemBar: case S::Op::kLdImg: case S::Op::kStImg:
        case S::Op::kAtomImg:
            return emit_mem(ins);
        case S::Op::kEmit: case S::Op::kEndPrim:
            return gs && gs_emit(ins.op == S::Op::kEmit, ins.unit);
        default:
            return emit_alu(ins);
    }
}



} // namespace fb::gcn::cg
