// Intel shader compiler: compute threads of Gfx6, which the media pipeline starts one by one
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Memory is reached in dwords through the render cache (Sandy Bridge PRM, volume 4 part 1, 3.9.7 and 3.9.8). There is no shared
// local memory: each running workgroup has a part of a buffer. The hardware checks buffer sizes in units of 16 bytes only, so
// the program compares every access with the size it gets from the driver.

#include "drivers/intel-xe/eu/isel.h"

namespace fb::xe::eu::cg {

namespace S = gpu::shader;

// The thread register follows the push constants. A barrier writes a byte to its start, which takes an even register.
const char* Isel::cs6_start() {
    bool even = false;
    for (const S::Inst& x : m.code) even |= x.op == S::Op::kBarrier && p.many_threads;
    if (even && (push_base + p.push_regs) & 1) {
        const PushRef pad = p.push.empty() ? PushRef{kDriverCb, 0} : p.push.back();
        p.push.push(pad), p.push.push(pad), ++p.push_regs;
        if (p.push.failed()) return "out of memory";
    }
    thread6 = push_base + p.push_regs;
    port_header();
    return nullptr;
}

Opnd Isel::cs6_thread(uint32_t dw) const { return {scalar(grf(thread6, Type::kUD, dw * 4)), kNoV}; }

// Threads start with 16 channels on: those behind the end of the workgroup skip the program. With 8 in use the others have to be
// off as well, a loop that all 8 have left would go on for them.
void Isel::cs6_lanes() {
    const uint32_t* s = m.local_size;
    if (simd == 16 && !(s[0] * s[1] * s[2] % simd)) return;
    once(emit(Op::kMov, Opnd{flag(0), kNoV}, Opnd{scalar(grf(thread6, Type::kUW, kCsLanes * 4)), kNoV}));
    emit(Op::kIf, Opnd{null_reg(Type::kD), kNoV}).i.pred = kPredNormal;
    ++top_guards;
}

// The data port keeps the order of a thread's accesses, so the answer to a read comes after all of them are done
void Isel::fence6() {
    const bool shared = m.sbufs.empty() && m.images.empty();
    if (shared && (!m.shared_bytes || !p.many_threads)) return;
    const Opnd msg = payload(1);
    msg_header(msg, scratch_hdr);
    const uint8_t bti = shared ? static_cast<uint8_t>(kBtShared)
                        : m.sbufs.empty() ? image_access(m.images[0].unit).bti : static_cast<uint8_t>(kBtBuf + m.sbufs[0].binding);
    const Opnd r = send(hdc_oword_block(false, bti, 1, true, g), msg, 1, 1, true);
    width(code.back(), 8).i.nomask = true, code.back().order = kOrderWrite;
    once(emit(Op::kMov, Opnd{null_reg(), kNoV}, Opnd{scalar(r.r), r.v})).order = kOrderWrite; // waits for it
}

// Payload dword 2: barrier id of the thread and the register for the barrier's byte
void Isel::barrier6() {
    const Opnd msg = payload(1), id = vtmp(Type::kUD);
    msg_header(msg, imm(0, Type::kUD));
    Opnd to = msg;
    to.r = offset(retype(msg.r, Type::kUD), 8);
    once(emit(Op::kAnd, id, Opnd{scalar(grf(0, Type::kUD, 8)), kNoV}, imm(barrier_id_mask(g), Type::kUD)));
    once(emit(Op::kOr, to, Opnd{scalar(id.r), id.v}, imm(thread6 << 16, Type::kUD))).partial = true;
    send(gateway(Gateway::kBarrier, g), msg, 1, 0);
    width(code.back(), 8).i.nomask = true, code.back().order = kOrderWrite;
    const Opnd n{scalar(arf(kArfNotify, Type::kUD)), kNoV};
    once(emit(Op::kWait, n, n)).order = kOrderWrite;
    once(emit(Op::kMov, Opnd{null_reg(), kNoV}, cs6_thread(kCsBarrier))).order = kOrderWrite; // keeps the register in use
}

// Sets f0.0 where dword `at` is inside the buffer, or the shared memory. False when it never is, pred: the flag has to be used.
bool Isel::inside6(const S::Inst& x, bool buf, Opnd at, bool& pred) {
    const uint32_t shared = m.shared_bytes / 4;
    pred = buf || !at.r.is_imm();
    if (!pred) return static_cast<uint32_t>(at.r.imm) < shared;
    if (!buf) return cmp(kCmL, at, imm(shared, Type::kUD)), shared != 0;
    cmp(kCmG, push_const(static_cast<uint32_t>(push_slot(kDriverCb, kCsSizes + x.unit / 4u)), x.unit % 4u, Type::kUD), at);
    return true;
}

// Dword `add` behind a, an offset in dwords
Opnd Isel::behind(Opnd a, uint32_t add) {
    if (a.r.is_imm()) return imm(static_cast<uint32_t>(a.r.imm) + add, Type::kUD);
    return add ? calc(Op::kAdd, Type::kUD, a, imm(add, Type::kUD)) : a;
}

// Offset of an access from the start of its surface
Opnd Isel::surface6(bool buf, Opnd at) { return buf ? at : calc(Op::kAdd, Type::kUD, at, cs6_thread(kCsShared)); }

Opnd Isel::dwords(Opnd bytes) {
    if (bytes.r.is_imm()) return imm(static_cast<uint32_t>(bytes.r.imm) >> 2, Type::kUD);
    return calc(Op::kShr, Type::kUD, bytes, imm(2, Type::kUD));
}

// Reads the dword at of a surface, or writes v. pred: in the channels of f0.0, others read 0
Opnd Isel::dword6(uint8_t bti, Opnd at, const Opnd* v, bool pred) {
    const uint32_t n = 1 + (v ? 2 : 1) * wr;
    const Opnd msg = payload(n);
    msg_header(msg, scratch_hdr), msg_mov(msg, 1, at);
    if (v) msg_mov(msg, 1 + wr, *v);
    const Opnd r = send(hdc_dword_scattered(v, bti, simd, g), msg, n, v ? 0 : wr, true);
    code.back().order = v ? kOrderWrite : kOrderRead;
    if (pred) code.back().i.pred = kPredNormal;
    return v ? Opnd{} : selected(resp(r, 0, Type::kUD), pred);
}

void Isel::mem_access6(const S::Inst& x) {
    const bool buf = x.op == S::Op::kLdG || x.op == S::Op::kStG, st = x.op == S::Op::kStG || x.op == S::Op::kStS;
    const uint8_t bti = static_cast<uint8_t>(buf ? kBtBuf + x.unit : kBtShared);
    const Opnd base = dwords(fetch(x.src[0], 0, Type::kUD, false));
    Opnd val[4];
    for (uint32_t c = 0; st && c < 4; ++c)
        if (x.dst.mask >> c & 1) val[c] = fetch(x.src[1], c, Type::kUD, false);
    for (uint32_t c = 0; c < 4; ++c) {
        if (!(x.dst.mask >> c & 1)) continue;
        const Opnd at = behind(base, c);
        bool pred = false;
        if (!st) val[c] = imm(0, Type::kUD);
        if (!inside6(x, buf, at, pred)) continue;
        const Opnd r = dword6(bti, surface6(buf, at), st ? &val[c] : nullptr, pred);
        if (!st) val[c] = r;
    }
    for (uint32_t c = 0; !st && c < 4; ++c)
        if (x.dst.mask >> c & 1) store(x.dst, c, val[c]);
}

void Isel::mem_atomic6(const S::Inst& x, Atomic op) {
    const bool buf = x.op == S::Op::kAtomG, cx = op == Atomic::kCmpWr;
    const Opnd at = dwords(fetch(x.src[0], 0, Type::kUD, false)), v = fetch(x.src[1], 0, Type::kUD, false);
    const Opnd c = cx ? fetch(x.src[2], 0, Type::kUD, false) : Opnd{};
    bool pred = false;
    if (!inside6(x, buf, at, pred)) return atomic_result(x, imm(0, Type::kUD));
    atomic_result(x, atomic6(op, static_cast<uint8_t>(buf ? kBtBuf + x.unit : kBtShared), surface6(buf, at), v, c, pred));
}

// Messages for 8 channels: offsets, the new value, the one to compare with. They always return the old value.
Opnd Isel::atomic6(Atomic op, uint8_t bti, Opnd off, Opnd v, Opnd c, bool pred) {
    const bool cx = op == Atomic::kCmpWr;
    const Opnd old = vtmp(Type::kUD);
    emit(Op::kMov, old, imm(0, Type::kUD));
    const uint32_t n = cx ? 4 : 3;
    for (uint32_t h = 0; h < wr; ++h) {
        const Opnd msg = payload(n);
        msg_header(msg, scratch_hdr);
        msg_mov(msg, 1, part(off, h)), width(code.back(), 8, 8 * h);
        msg_mov(msg, 2, part(v, h)), width(code.back(), 8, 8 * h);
        if (cx) msg_mov(msg, 3, part(c, h)), width(code.back(), 8, 8 * h);
        const Opnd r = send(hdc_dword_atomic(op, bti, g), msg, n, 1, true);
        width(code.back(), 8, 8 * h).order = kOrderWrite;
        if (pred) code.back().i.pred = kPredNormal;
        VInst& got = width(emit(Op::kMov, part(old, h), r), 8, 8 * h);
        got.partial = true;
        if (pred) got.i.pred = kPredNormal;
    }
    return old;
}

// Texel at of an image where f0.0 is set. There is no write below a dword: two atomics clear and set the bits of a smaller texel
// and leave those beside it alone.
void Isel::raw_image6(const S::Inst& x, Atomic op, const ImageAccess& ia, Opnd at, const Opnd val[4], Opnd cmpv, Opnd raw[4]) {
    const bool st = x.op == S::Op::kStImg;
    if (ia.bytes < 4) {
        Opnd byte = ia.bytes > 1 ? calc(Op::kShl, Type::kUD, at, imm(1, Type::kUD)) : at;
        if (ia.skew) byte = calc(Op::kAdd, Type::kUD, byte, imm(ia.skew, Type::kUD));
        const Opnd dw = dwords(byte);
        const Opnd bit = calc(Op::kShl, Type::kUD, calc(Op::kAnd, Type::kUD, byte, imm(3, Type::kUD)), imm(3, Type::kUD));
        if (!st) {
            raw[0] = calc(Op::kShr, Type::kUD, dword6(ia.bti, dw, nullptr, true), bit);
            return;
        }
        const Opnd bits = calc(Op::kShl, Type::kUD, materialize(imm((1u << 8 * ia.bytes) - 1, Type::kUD)), bit);
        const Opnd put = calc(Op::kShl, Type::kUD, materialize(val[0]), bit);
        atomic6(Atomic::kAnd, ia.bti, dw, calc(Op::kNot, Type::kUD, bits), {}, true);
        atomic6(Atomic::kOr, ia.bti, dw, put, {}, true);
        return;
    }
    const uint32_t words = ia.bytes / 4u;
    const Opnd first = words > 1 ? calc(Op::kShl, Type::kUD, at, imm(static_cast<uint32_t>(__builtin_ctz(words)), Type::kUD)) : at;
    const Opnd dw = behind(first, ia.skew / 4u);
    if (x.op == S::Op::kAtomImg) {
        raw[0] = atomic6(op, ia.bti, dw, val[0], cmpv, true);
        return;
    }
    uint32_t used = 0;
    for (uint32_t k = 0; k < 4; ++k)
        if (st || (x.dst.mask >> k & 1 && ia.bits[k])) used |= 1u << (st ? k : ia.off[k] / 32u);
    for (uint32_t k = 0; k < words; ++k)
        if (used >> k & 1) raw[k] = dword6(ia.bti, behind(dw, k), st ? &val[k] : nullptr, true);
}

// Each hardware thread has a slot: unit (sr0.0 bits 11:8) times 8 and its thread (bits 2:0)
const char* cs6_scratch(Vec<Inst>& prog, uint32_t thread) {
    Vec<Inst> all;
    const auto put = [&](Op op, Reg dst, Reg a, Reg b) {
        Inst i;
        i.op = op, i.exec = 1, i.nomask = true, i.dst = dst, i.src[0] = a, i.src[1] = b;
        all.push(i);
    };
    const auto at = [](uint32_t nr, uint32_t dw) { return scalar(grf(nr, Type::kUD, dw * 4)); };
    const Reg tmp = at(thread, kCsBarrier), base = at(thread, kCsScratch), log = at(thread, kCsScratchLog);
    const Reg size = at(0, 3), space = at(0, 5), id = scalar(arf(kArfState, Type::kUD));
    put(Op::kShr, tmp, id, imm_ud(5)), put(Op::kAnd, tmp, tmp, imm_ud(0xf << 3));
    put(Op::kShl, tmp, tmp, log), put(Op::kAdd, base, base, tmp);
    put(Op::kAnd, tmp, id, imm_ud(7)), put(Op::kShl, tmp, tmp, log), put(Op::kAdd, base, base, tmp);
    put(Op::kAnd, space, space, imm_ud(0x3ff)), put(Op::kOr, space, space, base);
    put(Op::kAdd, size, size, log), put(Op::kAdd, size, size, imm_d(-10)); // 1 KB << code
    return all.append(prog.data(), prog.size()) && !all.failed() ? (prog = static_cast<Vec<Inst>&&>(all), nullptr) : "out of memory";
}

} // namespace fb::xe::eu::cg
