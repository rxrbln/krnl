// Intel shader compiler: compute thread payload, storage buffers, shared memory, images, atomics and barriers
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Payload and messages follow Mesa for verx10 120 and 75 (brw_cs_thread_payload, emit_barrier, emit_cs_terminate,
// lower_hdc_memory_fence_and_interlock). Data port messages of compute threads have no header.

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

namespace {

Atomic hw_atomic(S::AtomOp op) {
    switch (op) {
    case S::AtomOp::kAdd: return Atomic::kAdd;
    case S::AtomOp::kIMin: return Atomic::kIMin;
    case S::AtomOp::kIMax: return Atomic::kIMax;
    case S::AtomOp::kUMin: return Atomic::kUMin;
    case S::AtomOp::kUMax: return Atomic::kUMax;
    case S::AtomOp::kAnd: return Atomic::kAnd;
    case S::AtomOp::kOr: return Atomic::kOr;
    case S::AtomOp::kXor: return Atomic::kXor;
    case S::AtomOp::kXchg: return Atomic::kMov;
    case S::AtomOp::kCmpXchg: return Atomic::kCmpWr;
    }
    return Atomic::kAdd;
}

constexpr uint32_t fbits(float f) { return __builtin_bit_cast(uint32_t, f); }
constexpr uint32_t pow2(int32_t e) { return static_cast<uint32_t>(127 + e) << 23; } // bits of 2^e

} // namespace

// ------------------------------------------------------------------------------------------- payload

// g0 header, push constants from g1 on, then a GRF of 16-bit ids per set and workgroup dimension with more than one invocation
const char* Isel::cs_prologue() {
    const uint32_t* size = m.local_size;
    Vec<uint8_t> used;
    if (!used_inputs(used)) return "out of memory";
    uint32_t ids = 0;
    for (uint32_t i = 0; i < m.inputs.size(); ++i) {
        const S::Sem s = m.inputs[i].sem;
        if (!used[i]) continue;
        ids |= s == S::Sem::kLocalId || s == S::Sem::kGlobalId ? used[i] & 7u : s == S::Sem::kLocalIndex ? 7u : 0;
    }
    p.grf_start = push_base = 1;
    const bool old = g.verx10 < 70;
    if (const char* e = old ? cs6_start() : nullptr) return e;
    if (m.shared_bytes && g.verx10 == 75) { // the index of the shared memory goes from the header to the state register
        const Opnd sr{arf(kArfState, Type::kUW, 4), kNoV};
        once(emit(Op::kMov, sr, Opnd{scalar(grf(0, Type::kUW, 2)), kNoV})).order = kOrderWrite;
    }
    uint32_t next = push_base + p.push_regs + old;
    Vec<Opnd> locals; // x, y, z of each set
    if (!locals.resize(size_t{p.sets} * 3)) return "out of memory";
    for (uint32_t k = 0; k < p.sets * 3; ++k) {
        const uint32_t c = k % 3;
        locals[k] = imm(0, Type::kUD);
        if (size[c] <= 1 || !(ids >> c & 1)) continue;
        p.local_ids |= static_cast<uint8_t>(1u << c);
        locals[k] = vtmp(Type::kUD);
        emit(Op::kMov, locals[k], phys(next++, Type::kUW));
    }
    payload_end = next > kFirstGrf ? next : kFirstGrf;

    constexpr uint8_t kGroupDw[] = {1, 6, 7};
    auto group = [&](uint32_t c) { return old ? cs6_thread(kCsGroup + c) : Opnd{scalar(grf(0, Type::kUD, kGroupDw[c] * 4u)), kNoV}; };
    for (uint32_t i = 0; i < m.inputs.size(); ++i) {
        const S::Sem s = m.inputs[i].sem;
        Opnd* v = &in[i * 4];
        const Opnd* local = locals.data() + (m.inputs[i].index < p.sets ? m.inputs[i].index * 3u : 0);
        for (uint32_t c = 0; c < 3; ++c) {
            if (!(used[i] >> c & 1)) continue;
            if (s == S::Sem::kLocalId) {
                v[c] = local[c];
            } else if (s == S::Sem::kGroupId) {
                v[c] = group(c);
            } else if (s == S::Sem::kNumGroups) {
                v[c] = push_const(static_cast<uint32_t>(push_slot(kDriverCb, 0)), c, Type::kUD);
            } else if (s == S::Sem::kGlobalId) {
                v[c] = group(c);
                if (size[c] <= 1) continue;
                const Opnd first = vtmp(Type::kUD), id = vtmp(Type::kUD);
                imul(first, group(c), imm(size[c], Type::kUD));
                emit(Op::kAdd, id, first, local[c]);
                v[c] = id;
            } else if (s == S::Sem::kLocalIndex && !c) { // x + size.x * (y + size.y * z)
                Opnd at = local[2];
                for (uint32_t d = 2; d-- > 0;) {
                    const Opnd row = vtmp(Type::kUD), sum = vtmp(Type::kUD);
                    if (!at.r.is_imm()) imul(row, at, imm(size[d], Type::kUD));
                    if (at.r.is_imm()) at = local[d];
                    else if (local[d].r.is_imm()) at = row;
                    else emit(Op::kAdd, sum, row, local[d]), at = sum;
                }
                v[0] = at;
            }
        }
    }
    if (old) cs6_lanes();
    return err;
}

void Isel::cs_end() {
    if (g.verx10 < 70) fence6(); // nothing waits for writes of a thread that has ended
    const Opnd msg = payload(1, true);
    msg_header(msg, phys(0, Type::kUD));
    send(thread_end(g), msg, 1, 0);
    width(code.back(), 8).i.nomask = code.back().i.eot = true;
}

// ------------------------------------------------------------------------------------------- barriers

void Isel::sync(uint8_t fn) {
    VInst v;
    v.i.op = Op::kSync, v.i.cmod = fn, v.i.dst = null_reg(Type::kUB), v.i.src[0] = null_reg(Type::kUB);
    once(push(v)).order = kOrderWrite;
}

// Accesses before are done for every invocation that runs after it. The only thread of a workgroup sees its own shared
// memory accesses in order anyway.
void Isel::fence() {
    if (g.verx10 < 70) return fence6();
    bool shared = false;
    for (const S::Inst& x : m.code) shared |= x.op == S::Op::kLdS || x.op == S::Op::kStS || x.op == S::Op::kAtomS;
    const bool one = g.verx10 < 110; // covers the shared memory, too
    const bool control = m.stage == S::Stage::kTessCtrl && p.gs_invocations > 1;
    const bool outputs = control && !g.vec4_dispatch; // Mesa orders these with the same fence
    if (control && !outputs) { // writes to the URB are done before a read behind them returns
        const Opnd r = read_vec4(tess.patch, 0, nullptr);
        code.back().order = kOrderWrite;
        once(emit(Op::kMov, Opnd{null_reg(), kNoV}, Opnd{scalar(r.r), r.v})).order = kOrderWrite;
    }
    bool need[2] = {!m.sbufs.empty() || !m.images.empty() || outputs, shared && p.many_threads};
    if (one) need[0] |= need[1], need[1] = false;
    else if (g.verx10 >= 120) sync(kSyncAllWr); // Gfx11 has no SYNC: its fences wait for the writes (ICL vol 9 Memory Fence)
    for (uint32_t slm = 0; slm < 2; ++slm) {
        if (!need[slm]) continue;
        // before Gfx12 a SEND of one channel obeys the region rules (ExecSize >= Width): Gfx11 has two fences
        const Opnd r = send(hdc_fence(true, slm ? kBtiSlm : 0, g), g.verx10 < 120 ? Opnd{scalar(grf(0, Type::kUD)), kNoV} : phys(0, Type::kUD), 1, 1, true);
        once(code.back()).order = kOrderWrite;
        once(emit(Op::kMov, Opnd{null_reg(), kNoV}, Opnd{scalar(r.r), r.v})).order = kOrderWrite; // waits for it
    }
}

void Isel::barrier() {
    fence();
    const bool control = m.stage == S::Stage::kTessCtrl; // gs_invocations threads
    if (control ? p.gs_invocations == 1 : !p.many_threads) return;
    p.barrier = true;
    if (g.verx10 < 70) return barrier6();
    const Opnd msg = payload(1);
    msg_header(msg, imm(0, Type::kUD));
    Opnd id = msg;
    id.r = grf(0, Type::kUD, 8);
    const bool hull = control && g.vec4_dispatch; // the id is in bits 16:13 instead of 27:24
    const Opnd mask = imm(hull ? 0x1e000 : barrier_id_mask(g), Type::kUD);
    once(emit(Op::kAnd, id, Opnd{scalar(grf(0, Type::kUD, 8)), kNoV}, mask)).partial = true;
    Opnd from = id;
    from.r = scalar(id.r);
    if (hull) once(emit(Op::kShl, id, from, imm(11, Type::kUD))).partial = true;
    const Opnd count = imm(p.gs_invocations << (hull ? 9 : 8) | 1u << 15, Type::kUD); // by the gateway itself
    if (control) once(emit(Op::kOr, id, from, count)).partial = true;
    send(gateway(Gateway::kBarrier, g), msg, 1, 0);
    width(code.back(), 8).i.nomask = true, code.back().order = kOrderWrite;
    if (g.verx10 >= 120) return sync(kSyncBar);
    const Opnd n{scalar(arf(kArfNotify, Type::kUD)), kNoV}; // counts down on the notification register
    once(emit(Op::kWait, n, n)).order = kOrderWrite;
}

// ------------------------------------------------------------------------------------------- buffers

// Discarded pixels and those that only serve derivatives store nothing
void Isel::live_only(VInst& send) {
    if (live) send.i.pred = kPredNormal, send.i.flag = live_flag;
}

// SIMD4x2 threads: the first channel of each vertex or primitive stores for all four, one: there is only the first of them
void Isel::live_vec4(bool one) {
    for (const S::StorageBuf& b : m.sbufs) live |= b.writes;
    for (const S::Image& i : m.images) live |= i.writes;
    if (live) once(emit(Op::kMov, Opnd{flag(live_flag), kNoV}, imm(one ? 0x01 : 0x11, Type::kUW)));
}

// Answer to the first channel of a vertex for all four: atomics have only this one, loads may differ while others write, and
// the channels have to leave loops together
Opnd Isel::of_vertex(Opnd v) {
    if (!g.vec4_dispatch || m.stage == S::Stage::kFragment || m.stage == S::Stage::kCompute || v.r.is_imm()) return v;
    const Opnd r = vtmp(Type::kUD);
    v.r = region(v.r, 4, 4, 0);
    emit(Op::kMov, r, v);
    return r;
}

// Limits an access of `bytes` at a to the shared memory of the workgroup, which the hardware does not know exactly; storage
// buffer surfaces check every dword. False when the access is never inside, pred: f0.0 selects the channels that are.
bool Isel::slm_range(Opnd a, uint32_t bytes, bool& pred) {
    const uint32_t size = m.shared_bytes;
    if (a.r.is_imm()) return a.r.imm + bytes <= size;
    if (bytes > size) return false;
    cmp(kCmLe, a, imm(size - bytes, Type::kUD));
    return pred = true;
}

void Isel::mem_access(const S::Inst& x) {
    if (g.verx10 < 70) return mem_access6(x);
    const bool buf = x.op == S::Op::kLdG || x.op == S::Op::kStG, st = x.op == S::Op::kStG || x.op == S::Op::kStS;
    const uint8_t bti = buf ? static_cast<uint8_t>(kBtBuf + x.unit) : kBtiSlm;
    const uint32_t mask = x.dst.mask & S::kMaskAll;
    const Opnd base = fetch(x.src[0], 0, Type::kUD, false);
    Opnd val[4];
    for (uint32_t c = 0; st && c < 4; ++c)
        if (mask >> c & 1) val[c] = fetch(x.src[1], c, Type::kUD, false);
    for (uint32_t at = 0; mask >> at;) {
        if (!(mask >> at & 1)) {
            ++at;
            continue;
        }
        // stores take the runs of the mask, a load the dwords from the first to the last one wanted
        const uint32_t n = st ? static_cast<uint32_t>(__builtin_ctz(~(mask >> at))) : 32u - static_cast<uint32_t>(__builtin_clz(mask >> at));
        Opnd a = base;
        if (at && base.r.is_imm()) a = imm(static_cast<uint32_t>(base.r.imm) + 4 * at, Type::kUD);
        else if (at) a = vtmp(Type::kUD), emit(Op::kAdd, a, base, imm(4 * at, Type::kUD));
        bool pred = false;
        const bool inside = buf || slm_range(a, 4 * n, pred);
        Opnd r;
        if (inside) {
            const Opnd msg = payload(wr * (st ? 1 + n : 1));
            msg_mov(msg, 0, a);
            for (uint32_t k = 0; st && k < n; ++k) msg_mov(msg, wr * (1 + k), val[at + k]);
            r = send(hdc_untyped(st, bti, n, simd, g), msg, wr * (st ? 1 + n : 1), st ? 0 : wr * n);
            code.back().order = st ? kOrderWrite : kOrderRead;
            if (pred) code.back().i.pred = kPredNormal;
            else if (st) live_only(code.back());
        }
        for (uint32_t k = 0; !st && k < n; ++k)
            if (mask >> (at + k) & 1) val[at + k] = inside ? of_vertex(selected(resp(r, k, Type::kUD), pred)) : imm(0, Type::kUD);
        at += n;
    }
    for (uint32_t c = 0; !st && c < 4; ++c)
        if (mask >> c & 1) store(x.dst, c, val[c]);
}

// Value v where f0.0 is set when pred, 0 elsewhere
Opnd Isel::selected(Opnd v, bool pred) {
    if (!pred) return v;
    const Opnd r = vtmp(Type::kUD);
    emit(Op::kMov, r, imm(0, Type::kUD));
    pmov(r, v);
    return r;
}

void Isel::mem_atomic(const S::Inst& x) {
    if (g.verx10 < 70) return mem_atomic6(x, hw_atomic(x.atom));
    const bool buf = x.op == S::Op::kAtomG, cx = x.atom == S::AtomOp::kCmpXchg;
    const Opnd a = fetch(x.src[0], 0, Type::kUD, false), v = fetch(x.src[1], 0, Type::kUD, false);
    const Opnd c = cx ? fetch(x.src[2], 0, Type::kUD, false) : Opnd{};
    const bool ret = x.dst.file != S::File::kNone && (x.dst.mask & 1);
    bool pred = false;
    Opnd old = imm(0, Type::kUD);
    if (buf || slm_range(a, 4, pred)) {
        const uint32_t n = wr * (cx ? 3 : 2);
        const Opnd msg = payload(n);
        msg_mov(msg, 0, a);
        if (cx) msg_mov(msg, wr, c);
        msg_mov(msg, n - wr, v);
        const Opnd r = send(hdc_untyped_atomic(hw_atomic(x.atom), buf ? static_cast<uint8_t>(kBtBuf + x.unit) : kBtiSlm, simd, ret, g), msg, n,
                            ret ? wr : 0);
        code.back().order = kOrderWrite;
        if (pred) code.back().i.pred = kPredNormal;
        else live_only(code.back());
        if (ret) old = of_vertex(selected(resp(r, 0, Type::kUD), pred));
    }
    atomic_result(x, old);
}

void Isel::atomic_result(const S::Inst& x, Opnd old) {
    if (x.dst.file == S::File::kNone) return;
    for (uint32_t c = 0; c < 4; ++c)
        if (x.dst.mask >> c & 1) store(x.dst, c, c ? imm(0, Type::kUD) : old);
}

// ------------------------------------------------------------------------------------------- images

ImageAccess Isel::image_access(uint32_t unit) const {
    if (o.images) return o.images[unit];
    ImageAccess a;
    a.bti = static_cast<uint8_t>(kBtImage + unit);
    if (g.verx10 < 90) a.pack = ImageAccess::Pack::kUint, a.bytes = 4, a.bits[0] = 32, a.integer = true;
    return a;
}

// Byte of a texel in Y tiles: 128 bytes x 32 rows, stored by columns of 16 bytes. pitch: bytes of a row of tiles
// Texels of 16 bytes are in X tiles on Gfx6: 512 bytes x 8 rows, stored by rows.
Opnd Isel::y_tiled(const S::Inst& in, const ImageAccess& ia, Opnd x, Opnd y, Opnd z, Opnd pitch) {
    const uint32_t slot = static_cast<uint32_t>(push_slot(kDriverCb, kImagePlace + in.unit));
    auto at = [&](uint32_t k) { return push_const(slot, k, Type::kUD); };
    auto op = [&](Op o, Opnd a, Opnd b) { return calc(o, Type::kUD, a, b); };
    auto num = [&](uint32_t v) { return imm(v, Type::kUD); };
    auto mul = [&](Opnd a, Opnd b) {
        const Opnd r = vtmp(Type::kUD);
        imul(r, a, b);
        return r;
    };
    if (S::is_ms(in.target)) { // of depth: 2x2 pixels have a block of 2x2 texels for each of 4 samples
        const Opnd s = fetch(in.src[0], in.target == S::TexTarget::k2DMS ? 2 : 3, Type::kUD, false);
        auto spread = [&](Opnd a, Opnd bit) {
            return op(Op::kAdd, op(Op::kAdd, a, op(Op::kAnd, a, num(~1u))), op(Op::kAnd, bit, num(2)));
        };
        x = spread(x, op(Op::kShl, s, num(1))), y = spread(y, s);
    }
    Opnd col = op(Op::kAdd, x, at(0)), row = y.r.is_imm() ? op(Op::kAdd, at(1), y) : op(Op::kAdd, y, at(1));
    if (in.target == S::TexTarget::k3D) { // level l has 2^l slices beside each other
        if (z.r.is_imm()) z = materialize(z);
        const Opnd l = op(Op::kShr, at(3), num(16)), down = op(Op::kShr, z, l), back = op(Op::kShl, down, l);
        col = op(Op::kAdd, col, mul(op(Op::kXor, z, back), op(Op::kAnd, at(3), num(0xffff))));
        z = down;
    }
    if (!z.r.is_imm() || z.r.imm) row = op(Op::kAdd, row, mul(z, at(2)));
    if (ia.bytes > 1) col = op(Op::kShl, col, num(static_cast<uint32_t>(__builtin_ctz(ia.bytes))));
    if (g.verx10 < 70 && ia.bytes == 16) {
        const Opnd tile = op(Op::kAdd, mul(op(Op::kShr, row, num(3)), pitch), op(Op::kShl, op(Op::kShr, col, num(9)), num(12)));
        return op(Op::kAdd, tile, op(Op::kAdd, op(Op::kShl, op(Op::kAnd, row, num(7)), num(9)), op(Op::kAnd, col, num(511))));
    }
    const Opnd tiles = op(Op::kAdd, mul(op(Op::kShr, row, num(5)), pitch), op(Op::kShl, op(Op::kShr, col, num(7)), num(12)));
    const Opnd column = op(Op::kShl, op(Op::kAnd, col, num(0x70)), num(5)), line = op(Op::kShl, op(Op::kAnd, row, num(31)), num(4));
    return op(Op::kAdd, op(Op::kAdd, tiles, column), op(Op::kAdd, line, op(Op::kAnd, col, num(15))));
}

// Tiled images are surfaces addressed by texel and layer. Linear ones are typed buffer surfaces of their texels, each
// kImageTexels long, or a raw buffer: the index of the texel is computed here.
void Isel::image(const S::Inst& x) {
    const bool st = x.op == S::Op::kStImg, atom = x.op == S::Op::kAtomImg, cx = atom && x.atom == S::AtomOp::kCmpXchg;
    const ImageAccess ia = image_access(x.unit);
    if (!ia.bytes && g.verx10 < 90) return fail("typed image access");
    const uint32_t mask = x.dst.mask & S::kMaskAll;

    Opnd c[3] = {fetch(x.src[0], 0, Type::kUD, false), imm(0, Type::kUD), imm(0, Type::kUD)};
    bool used[3] = {true, false, false};
    const bool flat = S::is_1d(x.target), line = x.target == S::TexTarget::k1DArray;
    if (!flat && !line) c[1] = fetch(x.src[0], 1, Type::kUD, false), used[1] = true;
    if (!flat && x.target != S::TexTarget::k2D && x.target != S::TexTarget::k2DMS)
        c[2] = fetch(x.src[0], line ? 1 : 2, Type::kUD, false), used[2] = true;
    Opnd val[4], cmpv;
    for (uint32_t k = 0; k < (st ? 4u : atom ? 1u : 0u); ++k) val[k] = fetch(x.src[1], k, Type::kUD, false);
    if (cx) cmpv = fetch(x.src[2], 0, Type::kUD, false);
    if (atom && !ia.atomic) return atomic_result(x, imm(0, Type::kUD));

    // driver vec4: width, height, depth or layers, texels from a row to the next
    const uint32_t slot = static_cast<uint32_t>(push_slot(kDriverCb, 1u + x.unit));
    auto size = [&](uint32_t k) { return push_const(slot, k, Type::kUD); };
    Opnd at = c[0];
    const uint32_t coords = !ia.tiled ? 1 : used[2] ? 3 : 2;
    if (ia.tiled && ia.bytes) {
        at = y_tiled(x, ia, c[0], c[1], c[2], size(3));
    } else if (!ia.tiled && (used[1] || used[2])) {
        Opnd row = c[1];
        if (used[2] && used[1]) {
            const Opnd first = vtmp(Type::kUD), r = vtmp(Type::kUD);
            imul(first, c[2], size(1));
            emit(Op::kAdd, r, first, c[1]);
            row = r;
        } else if (used[2]) {
            row = c[2];
        }
        const Opnd first = vtmp(Type::kUD), r = vtmp(Type::kUD);
        imul(first, row, size(3));
        emit(Op::kAdd, r, first, c[0]);
        at = r;
    }
    if (st && !ia.bytes && ia.pack != ImageAccess::Pack::kNative) val[0] = pack_texel(ia, val);
    if (ia.bytes && (st || atom)) {
        Opnd w[4] = {val[0]};
        for (uint32_t k = 0; st && k < (ia.bytes + 3u) / 4; ++k) w[k] = pack_texel(ia, val, k);
        for (uint32_t k = 0; k < 4; ++k) val[k] = w[k];
    }
    Opnd res[4], raw[4];
    const bool native = ia.pack == ImageAccess::Pack::kNative;
    auto stored = [&](uint32_t k) { return native ? k < ia.channels : ia.bits[k] != 0; };
    uint32_t n = 0; // channels read
    for (uint32_t k = 0; !st && !atom && k < 4; ++k)
        if (mask >> k & 1 && stored(k)) n = native ? k + 1 : 1;
    const uint32_t regs_back = atom ? (x.dst.file != S::File::kNone && (mask & 1) ? 1 : 0) : st ? 0 : n;

    bool first = !live || !(st || atom);
    if (!first) once(emit(Op::kMov, Opnd{flag(0), kNoV}, Opnd{flag(live_flag), kNoV}));
    for (uint32_t k = 0; k < 3; ++k) { // f0.0: inside
        if (!used[k]) continue;
        cmp(kCmL, c[k], size(k));
        if (!first) code.back().i.pred = kPredNormal;
        first = false;
    }
    for (uint32_t k = 0; !st && !atom && k < 4; ++k)
        if (mask >> k & 1 && !stored(k)) res[k] = imm(k < 3 ? 0 : ia.integer ? 1 : fbits(1.0f), Type::kUD);
    if (ia.bytes) {
        for (uint32_t k = 0; !st && !atom && k < 4; ++k)
            if (mask >> k & 1 && stored(k)) n = ia.off[k] / 32u + 1;
        if (g.verx10 < 70) raw_image6(x, hw_atomic(x.atom), ia, at, val, cmpv, raw);
        else raw_image(x, ia, at, val, cmpv, atom ? regs_back : n, raw);
    }
    for (uint32_t k = 0; !ia.bytes && k < regs_back; ++k) raw[k] = vtmp(Type::kUD), emit(Op::kMov, raw[k], imm(0, Type::kUD));
    Opnd part_of; // surface that has the texel
    if (ia.surfaces > 1) {
        part_of = vtmp(Type::kUD);
        const Opnd rest = vtmp(Type::kUD);
        emit(Op::kShr, part_of, at, imm(kImageTexelBits, Type::kUD));
        VInst& out = emit(Op::kMov, part_of, imm(~0u, Type::kUD));
        out.i.pred = kPredNormal, out.i.pred_inv = out.partial = true;
        emit(Op::kAnd, rest, at, imm((1u << kImageTexelBits) - 1, Type::kUD));
        at = rest;
    }
    // Gfx7.0 images are raw buffers: typed messages would need the render cache and a header (IVB vol. 4 part 1 p.261)
    if (!ia.bytes && g.verx10 == 70 && (st || atom || n)) return fail("typed surface messages on Gfx7.0");
    for (uint32_t s = 0; !ia.bytes && (st || atom || n) && s < ia.surfaces; ++s) {
        if (ia.surfaces > 1) cmp(kCmZ, part_of, imm(s, Type::kUD));
        const uint8_t bti = static_cast<uint8_t>(ia.bti + s);
        for (uint32_t h = 0; h < wr; ++h) { // typed messages take 8 channels
            auto narrow = [&](VInst& v) -> VInst& { return width(v, 8, 8 * h); };
            const uint32_t data = st ? 4 : atom ? cx ? 2 : 1 : 0;
            const Opnd msg = payload(coords + data);
            for (uint32_t k = 0; k < coords; ++k) msg_mov(msg, k, part(k ? c[k] : at, h)), narrow(code.back());
            for (uint32_t k = 0; k < data; ++k) {
                const Opnd v = st ? native ? val[k] : k ? imm(0, Type::kUD) : val[0] : cx && !k ? cmpv : val[0];
                msg_mov(msg, coords + k, part(v, h)), narrow(code.back());
            }
            const Opnd r = send(atom ? hdc_typed_atomic(hw_atomic(x.atom), bti, 8 * h, regs_back != 0, g) : hdc_typed(st, bti, st ? 4 : n, 8 * h, g),
                                msg, coords + data, regs_back);
            narrow(code.back()).i.pred = kPredNormal, code.back().order = st || atom ? kOrderWrite : kOrderRead;
            for (uint32_t k = 0; k < regs_back; ++k) {
                Opnd from = r;
                from.r = offset(r.r, k * g.grf_bytes, g.grf_bytes);
                pmov(part(raw[k], h), from), narrow(code.back());
            }
        }
    }
    if (atom) return atomic_result(x, regs_back ? raw[0] : imm(0, Type::kUD));
    for (uint32_t k = 0; !st && k < 4; ++k) {
        if (!(mask >> k & 1)) continue;
        if (stored(k)) res[k] = native ? raw[k] : unpack_channel(ia, raw, k);
        store(x.dst, k, res[k]);
    }
}

// Texel at (in Y tiles: byte) of a raw buffer where f0.0 is set. back: dwords read, or the result of an atomic, 0 elsewhere.
void Isel::raw_image(const S::Inst& x, const ImageAccess& ia, Opnd at, const Opnd val[4], Opnd cmpv, uint32_t back, Opnd raw[4]) {
    const bool st = x.op == S::Op::kStImg, atom = x.op == S::Op::kAtomImg, small = ia.bytes < 4;
    if (!st && !atom && !back) return;
    Opnd a = at;
    if (ia.bytes > 1 && !ia.tiled) a = calc(Op::kShl, Type::kUD, a, imm(static_cast<uint32_t>(__builtin_ctz(ia.bytes)), Type::kUD));
    if (ia.skew) a = calc(Op::kAdd, Type::kUD, a, imm(ia.skew, Type::kUD));
    const uint32_t words = small ? 1 : ia.bytes / 4u, data = st ? words : !atom ? 0 : x.atom == S::AtomOp::kCmpXchg ? 2 : 1;
    const Opnd msg = payload(wr * (1 + data));
    msg_mov(msg, 0, a);
    if (data > 1 && atom) msg_mov(msg, wr, cmpv);
    for (uint32_t k = 0; st && k < data; ++k) msg_mov(msg, wr * (1 + k), val[k]);
    if (atom) msg_mov(msg, wr * data, val[0]);
    const Msg d = atom    ? hdc_untyped_atomic(hw_atomic(x.atom), ia.bti, simd, back != 0, g)
                  : small ? hdc_byte_scattered(st, ia.bti, ia.bytes * 8u, simd, g)
                          : hdc_untyped(st, ia.bti, st ? words : back, simd, g);
    const Opnd r = send(d, msg, wr * (1 + data), wr * back);
    code.back().i.pred = kPredNormal, code.back().order = st || atom ? kOrderWrite : kOrderRead;
    for (uint32_t k = 0; k < back; ++k) raw[k] = of_vertex(selected(resp(r, k, Type::kUD), true));
}

Opnd Isel::calc(Op op, Type t, Opnd a, Opnd b, Opnd c) {
    const Opnd r = vtmp(t);
    emit(op, r, a, b, c);
    return r;
}

Opnd Isel::power(Opnd x, float e) {
    const Opnd l = vtmp(Type::kF), r = vtmp(Type::kF);
    math(kMathLog, l, x);
    math(kMathExp, r, calc(Op::kMul, Type::kF, l, imm(fbits(e), Type::kF)));
    return r;
}

// Channel k of a texel read as an integer
Opnd Isel::unpack_channel(const ImageAccess& ia, const Opnd raw[4], uint32_t k) {
    using Pack = ImageAccess::Pack;
    const uint32_t w = ia.bits[k], at = ia.off[k] % 32u, max = w < 32 ? (1u << w) - 1 : ~0u;
    Opnd v = raw[ia.off[k] / 32u];
    if (w == 32) return v;
    if (ia.pack == Pack::kSint || ia.pack == Pack::kSnorm) {
        v = typed(v, Type::kD);
        if (at + w < 32) v = calc(Op::kShl, Type::kD, v, imm(32 - w - at, Type::kUD));
        v = calc(Op::kAsr, Type::kD, v, imm(32 - w, Type::kUD));
        if (ia.pack == Pack::kSint) return typed(v, Type::kUD);
        const Opnd u = calc(Op::kMul, Type::kF, calc(Op::kMov, Type::kF, v), imm(fbits(1.0f / static_cast<float>(max >> 1)), Type::kF));
        const Opnd r = vtmp(Type::kF);
        emit(Op::kSel, r, u, imm(fbits(-1.0f), Type::kF)).i.cmod = kCmGe;
        return typed(r, Type::kUD);
    }
    if (at) v = calc(Op::kShr, Type::kUD, v, imm(at, Type::kUD));
    // Gfx6 has no f16to32 and BDW flushes HF denormals (BDW vol 7 p.870): integer conversion there
    if (ia.pack == Pack::kFloat && (g.verx10 < 70 || g.verx10 == 80)) {
        const Opnd abs = unpack_ufloat(calc(Op::kAnd, Type::kUD, v, imm(0x7fff, Type::kUD)), 10);
        const Opnd sign = calc(Op::kShl, Type::kUD, calc(Op::kAnd, Type::kUD, v, imm(0x8000, Type::kUD)), imm(16, Type::kUD));
        return calc(Op::kOr, Type::kUD, abs, sign);
    }
    if (ia.pack == Pack::kFloat) {
        v = materialize(v);
        if (!g.has(Op::kF16to32)) { // Gfx9+: a MOV from the HF type, denormals kept by cr0.0 bit 10
            v.r = region(retype(v.r, Type::kHF), 16, 8, 2), halves = true;
            return typed(calc(Op::kMov, Type::kF, v), Type::kUD);
        }
        v.r = region(retype(v.r, Type::kW), 16, 8, 2);
        return typed(calc(Op::kF16to32, Type::kF, v), Type::kUD);
    }
    v = calc(Op::kAnd, Type::kUD, v, imm(max, Type::kUD));
    if (ia.pack == Pack::kUint) return v;
    if (ia.pack == Pack::kUfloat) return unpack_ufloat(v, w - 5);
    const Opnd f = calc(Op::kMov, Type::kF, v);
    const Opnd u = calc(Op::kMul, Type::kF, f, imm(fbits(1.0f / static_cast<float>(max)), Type::kF));
    if (!ia.srgb || k == 3) return typed(u, Type::kUD);
    const Opnd lin = calc(Op::kMul, Type::kF, u, imm(fbits(1.0f / 12.92f), Type::kF));
    const Opnd base = calc(Op::kMul, Type::kF, calc(Op::kAdd, Type::kF, u, imm(fbits(0.055f), Type::kF)), imm(fbits(1.0f / 1.055f), Type::kF));
    const Opnd curve = power(base, 2.4f);
    cmp(kCmLe, u, imm(fbits(0.04045f), Type::kF));
    return choose(lin, curve);
}

// Where f0.0 is set a, else b, both floats
Opnd Isel::choose(Opnd a, Opnd b) {
    const Opnd r = vtmp(Type::kF);
    emit(Op::kSel, r, a, b).i.pred = kPredNormal;
    return typed(r, Type::kUD);
}

// Float from 5 bits of exponent and man of mantissa
Opnd Isel::unpack_ufloat(Opnd v, uint32_t man) {
    const Opnd f = calc(Op::kMov, Type::kF, v);
    const Opnd n = calc(Op::kShl, Type::kUD, v, imm(23 - man, Type::kUD));
    const Opnd r = calc(Op::kAdd, Type::kUD, n, imm(112u << 23, Type::kUD));
    cmp(kCmGe, v, imm(31u << man, Type::kUD));
    pmov(r, imm(255u << 23, Type::kUD));
    const Opnd mant = calc(Op::kAnd, Type::kUD, n, imm(0x7fffffu, Type::kUD));
    const Opnd inf = calc(Op::kOr, Type::kUD, r, mant); // the mantissa of a NaN is kept
    const Opnd den = calc(Op::kMul, Type::kF, f, imm(pow2(-14 - static_cast<int32_t>(man)), Type::kF));
    cmp(kCmL, v, imm(1u << man, Type::kUD));
    return choose(den, typed(inf, Type::kF));
}

// A dword of the texel as an integer, rounded like the software pipe does it
Opnd Isel::pack_texel(const ImageAccess& ia, const Opnd v[4], uint32_t dword) {
    using Pack = ImageAccess::Pack;
    Opnd out;
    bool any = false;
    for (uint32_t k = 0; k < 4; ++k) {
        const uint32_t w = ia.bits[k], at = ia.off[k] % 32u;
        if (!w || ia.off[k] / 32u != dword) continue;
        if (w == 32) return v[k];
        const uint32_t max = (1u << w) - 1;
        Opnd b;
        if (ia.pack == Pack::kFloat && (g.verx10 < 70 || g.verx10 == 80)) { // without f32to16, or flushing HF denormals
            const Opnd f = materialize(typed(v[k], Type::kUD));
            const Opnd abs = pack_ufloat(calc(Op::kAnd, Type::kUD, f, imm(0x7fffffffu, Type::kUD)), 10);
            b = calc(Op::kOr, Type::kUD, abs, calc(Op::kAnd, Type::kUD, calc(Op::kShr, Type::kUD, f, imm(16, Type::kUD)), imm(0x8000, Type::kUD)));
        } else if (ia.pack == Pack::kFloat) {
            b = vtmp(Type::kUD);
            emit(Op::kMov, b, imm(0, Type::kUD));
            Opnd half = b;
            const bool hf = !g.has(Op::kF32to16); // Gfx9+: a MOV to the HF type
            halves |= hf;
            half.r = retype(b.r, hf ? Type::kHF : Type::kW), half.r.hstride = 2;
            emit(hf ? Op::kMov : Op::kF32to16, half, materialize(typed(v[k], Type::kF))).partial = true;
        } else if (ia.pack == Pack::kSnorm) {
            const Opnd lo = vtmp(Type::kF), f = vtmp(Type::kF);
            emit(Op::kSel, lo, materialize(typed(v[k], Type::kF)), imm(fbits(-1.0f), Type::kF)).i.cmod = kCmGe;
            emit(Op::kSel, f, lo, imm(fbits(1.0f), Type::kF)).i.cmod = kCmL;
            const Opnd n = calc(Op::kMov, Type::kD, calc(Op::kRnde, Type::kF, calc(Op::kMul, Type::kF, f, imm(fbits(static_cast<float>(max >> 1)), Type::kF))));
            b = calc(Op::kAnd, Type::kUD, typed(n, Type::kUD), imm(max, Type::kUD));
        } else if (ia.pack == Pack::kUint || ia.pack == Pack::kSint) {
            b = calc(Op::kAnd, Type::kUD, v[k], imm(max, Type::kUD));
        } else if (ia.pack == ImageAccess::Pack::kUfloat) {
            b = pack_ufloat(v[k], w - 5);
        } else {
            Opnd f = vtmp(Type::kF);
            emit(Op::kMov, f, typed(v[k], Type::kF)).i.sat = true;
            if (ia.srgb && k < 3) {
                const Opnd lin = calc(Op::kMul, Type::kF, f, imm(fbits(12.92f), Type::kF));
                const Opnd curve = calc(Op::kMad, Type::kF, imm(fbits(-0.055f), Type::kF), power(f, 1.0f / 2.4f), imm(fbits(1.055f), Type::kF));
                cmp(kCmLe, f, imm(fbits(0.0031308f), Type::kF));
                const Opnd r = vtmp(Type::kF);
                emit(Op::kSel, r, lin, curve).i.pred = kPredNormal;
                f = r;
            }
            b = calc(Op::kMov, Type::kUD, calc(Op::kMad, Type::kF, imm(fbits(0.5f), Type::kF), f, imm(fbits(static_cast<float>(max)), Type::kF)));
        }
        if (at) b = calc(Op::kShl, Type::kUD, b, imm(at, Type::kUD));
        out = any ? calc(Op::kOr, Type::kUD, out, b) : b, any = true;
    }
    return any ? out : imm(0, Type::kUD);
}

// Unsigned float of 5 exponent and man mantissa bits: nearest even, negative values 0, too large ones the largest finite.
// With 10 bits the size of a half float: too large ones are infinite.
Opnd Isel::pack_ufloat(Opnd x, uint32_t man) {
    const uint32_t sh = 23 - man, top = 31u << man, most = man == 10 ? top : top - 1, nan = man == 10 ? top | 0x200 : top + 1;
    const Opnd f = materialize(typed(x, Type::kF)), bits = typed(f, Type::kUD);
    const Opnd c = vtmp(Type::kF);
    emit(Op::kSel, c, f, imm(0, Type::kF)).i.cmod = kCmGe;
    // multiples of the smallest denormal below 2^-14, else the rebiased bits rounded as an integer
    const Opnd den = calc(Op::kMov, Type::kUD, calc(Op::kRnde, Type::kF, calc(Op::kMul, Type::kF, c, imm(pow2(14 + static_cast<int32_t>(man)), Type::kF))));
    const Opnd u = calc(Op::kAdd, Type::kUD, typed(c, Type::kUD), imm(0u - (112u << 23), Type::kUD));
    const Opnd odd = calc(Op::kAnd, Type::kUD, calc(Op::kShr, Type::kUD, u, imm(sh, Type::kUD)), imm(1, Type::kUD));
    const Opnd sum = calc(Op::kAdd, Type::kUD, calc(Op::kAdd, Type::kUD, u, imm((1u << (sh - 1)) - 1, Type::kUD)), odd);
    const Opnd norm = vtmp(Type::kUD);
    emit(Op::kSel, norm, calc(Op::kShr, Type::kUD, sum, imm(sh, Type::kUD)), imm(most, Type::kUD)).i.cmod = kCmL;
    const Opnd r = vtmp(Type::kUD);
    cmp(kCmL, c, imm(pow2(-14), Type::kF));
    emit(Op::kSel, r, den, norm).i.pred = kPredNormal;
    cmp(kCmZ, bits, imm(0x7f800000u, Type::kUD));
    pmov(r, imm(top, Type::kUD));
    cmp(kCmG, calc(Op::kAnd, Type::kUD, bits, imm(0x7fffffffu, Type::kUD)), imm(0x7f800000u, Type::kUD));
    pmov(r, imm(nan, Type::kUD));
    return r;
}

} // namespace fb::xe::eu::cg
