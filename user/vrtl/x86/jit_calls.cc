// vrtl: the calls of translated code: slow accesses, flags and rare instructions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "abi/endian.h"
#include "interp.h"
#include "jit.h"
#include "libc/string.h"
#include "machine.h"
#include "x86_alu.h"

namespace vrtl {

void JitState::settle() {
    const uint32_t bytes = flags >> 8;
    const FlagOp op = static_cast<FlagOp>(flags & 0xFFu);
    if (op == FlagOp::kNone) return;
    flags = 0;
    Alu alu{g.rflags, bytes};
    switch (op) {
    case FlagOp::kNone: break;
    case FlagOp::kAdd: alu.add(a, b, c); break;
    case FlagOp::kSub: alu.sub(a, b, c); break;
    case FlagOp::kLogic: alu.logic(a); break;
    case FlagOp::kInc:
    case FlagOp::kDec:
        alu.set(hw::kEflagsCf, b ? hw::kEflagsCf : 0);
        alu.step(a, op == FlagOp::kDec);
        break;
    case FlagOp::kShl: alu.shift(4, a, b); break;
    case FlagOp::kShr: alu.shift(5, a, b); break;
    case FlagOp::kSar: alu.shift(7, a, b); break;
    case FlagOp::kShld: alu.shift_double(false, a, b, c); break;
    case FlagOp::kShrd: alu.shift_double(true, a, b, c); break;
    case FlagOp::kProduct: alu.product(a); break;
    }
}

#ifdef GPU_HAVE_RIVR_JIT
constexpr uint64_t kPage = 1ull << JitState::kPageShift;

uintptr_t JitCalls::load(JitState* s, uintptr_t seg, uintptr_t offset, uintptr_t bytes) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    i._pf_fault = false;
    s->failed = 0;
    const uint32_t n = static_cast<uint32_t>(bytes);
    const uint64_t va = i.linear(static_cast<Seg>(seg), offset, n, false);
    if (i._ok && (va & (kPage - 1u)) + n <= kPage) {
        const Interpreter::Page* const p = i.page(va, false);
        if (!p) {
            s->failed = 1;
            i._ok = true;
            return 0;
        }
        const uint32_t at = static_cast<uint32_t>(va & (kPage - 1u));
        uint64_t v = 0;
        if (p->host) {
            memcpy(&v, p->host + at, n);
            v = abi::le64_to_cpu(v);
        } else if (p->planes) {
            i._device = i._vga_device = true;
            for (uint32_t b = 0; b < n; ++b) v |= uint64_t{p->planes->load(static_cast<uint32_t>(p->gpa + at - Vga::kWindow) + b)} << b * 8u;
        } else {
            i._device = true;
            v = i._cpu.device_load(p->gpa + at, n) & (~0ull >> (64u - n * 8u));
        }
        return static_cast<uintptr_t>(v);
    }
    const uint64_t v = i.load(va, n);
    s->failed = !i._ok;
    i._ok = true;
    return static_cast<uintptr_t>(v);
}

void JitCalls::store(JitState* s, uintptr_t seg, uintptr_t offset, uintptr_t bytes, uintptr_t v) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    i._pf_fault = false;
    s->failed = 0;
    const uint32_t n = static_cast<uint32_t>(bytes);
    const uint64_t va = i.linear(static_cast<Seg>(seg), offset, n, true);
    if (i._ok && (va & (kPage - 1u)) + n <= kPage) {
        const Interpreter::Page* const p = i.page(va, true);
        if (!p) {
            s->failed = 1;
            i._ok = true;
            return;
        }
        const uint32_t at = static_cast<uint32_t>(va & (kPage - 1u));
        if (p->planes) {
            i._device = i._vga_device = true;
            p->planes->store_bytes(static_cast<uint32_t>(p->gpa + at - Vga::kWindow), n, v);
            return;
        }
        if (p->host) {
            if (!p->write) return;
            const uint64_t image = abi::cpu_to_le64(v);
            if (!i._jit.code_page(p->gpa)) {
                memcpy(p->host + at, &image, n);
            } else if (memcmp(p->host + at, &image, n) != 0) {
                const bool hits = i._jit.has_code_bytes(p->gpa + at, n);
                if (hits && Jit::overlaps(*s->region, p->host + at, n)) {
                    s->failed = 1;
                    return;
                }
                memcpy(p->host + at, &image, n);
                if (hits && !i._jit.refresh_fields(p->gpa + at, n, p->host)) i._jit.invalidate_range(p->gpa + at, n);
            }
            return;
        }
        i._device = true;
        i._cpu.device_store(p->gpa + at, n, v);
        if (!i._linux_user) s->irq_pending = (i._machine.irq_pending() || i._cpu.lapic().pending() >= 0) ? 1u : 0u;
        return;
    }
    const uint64_t image = abi::cpu_to_le64(v);
    // The CPU would run the changed code from the next jump on.
    for (uint32_t done = 0; done < n && i._ok;) {
        const uint64_t cur = i._mode == 8 ? (va + done) : ((va + done) & 0xFFFFFFFFu);
        const Interpreter::Page* const p = i.page(cur, true);
        if (!p) break;
        const uint64_t at = cur % kPage;
        const uint32_t chunk = kPage - at < n - done ? static_cast<uint32_t>(kPage - at) : n - done;
        if (p->host) {
            const uint8_t* const src = reinterpret_cast<const uint8_t*>(&image) + done;
            if (memcmp(p->host + at, src, chunk) != 0 && i._jit.has_code_bytes(p->gpa + at, chunk) &&
                Jit::overlaps(*s->region, p->host + at, chunk))
                i._ok = false;
        }
        done += chunk;
    }
    if (i._ok) i.store(va, n, v);
    s->failed = !i._ok;
    if (i._ok && i._device && !i._linux_user) s->irq_pending = (i._machine.irq_pending() || i._cpu.lapic().pending() >= 0) ? 1u : 0u;
    i._ok = true;
}

uintptr_t JitCalls::condition(JitState* s, uintptr_t cc) {
    s->free_x87();
    s->settle();
    return Alu{s->g.rflags, 4}.condition(static_cast<uint32_t>(cc));
}

uintptr_t JitCalls::step(JitState* s, const void* insn) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    const Insn& in = *static_cast<const Insn*>(insn);
    const uint64_t next = s->g.rip + in.len;
    s->settle();
    if (s->x87_on_host && in.touches_x87()) s->x87_from_host();
    i._region_changed = false;
    if (!i.attempt(in)) {
        s->retry = 1;
        return 0;
    }
    if (!i._linux_user) s->irq_pending = (i._machine.irq_pending() || i._cpu.lapic().pending() >= 0) ? 1u : 0u;
    return s->g.rip == next && !i._last && !i._region_changed && !i._machine.stopped();
}

uintptr_t JitCalls::x87(JitState* s, uintptr_t code, uintptr_t low, uintptr_t mid, uintptr_t high) {
    if (s->x87_on_host) s->x87_from_host();
    X87& x = s->x87;
    const uint32_t op = code & 0xFFu, reg = (code >> 8) & 7u, rm = (code >> 12) & 7u;
    switch (static_cast<X87Part>(code >> 16)) {
    case X87Part::kLoad: return x.load(op, reg, {uint64_t{low} | uint64_t{mid} << 32, static_cast<uint16_t>(high)}), 0;
    case X87Part::kStore: {
        const X87::Operand v = x.store(op, reg);
        s->x87_mid = static_cast<uint32_t>(v.low >> 32), s->x87_high = v.high;
        return static_cast<uintptr_t>(v.low);
    }
    case X87Part::kStored: return x.stored(op, reg), 0;
    case X87Part::kCopy: return x.copy(0, rm), 0;
    case X87Part::kFlags: {
        const uint32_t flags = x.compare_flags(rm, reg == 5);
        if (op == 0xDF && flags != X87::kNoFlags) x.pop();
        return flags;
    }
    case X87Part::kArithmetic: return x.arithmetic(op & 7u, reg, static_cast<X87::Source>(op >> 4 & 3u), uint64_t{low} | uint64_t{mid} << 32, op >> 7), 0;
    case X87Part::kExtended: return x.extended((op & 1u) != 0);
    case X87Part::kToHost:
        if (!x.masked()) return 0;
        return s->x87_to_host(), 1;
    case X87Part::kFromHost: return 0;
    default: return x.execute(op, reg, rm);
    }
}

// All exceptions are masked.
uintptr_t JitCalls::x87_number(JitState* s, uintptr_t code, uintptr_t a, uintptr_t b, uintptr_t ses) {
    static constexpr uint8_t kFlags[] = {hw::kEflagsCf, hw::kEflagsZf, 0, hw::kEflagsZf | hw::kEflagsPf | hw::kEflagsCf};
    X87& x = s->x87;
    F80Unit u(x.cw);
    const F80 m{a, static_cast<uint16_t>(ses)}, n{b, static_cast<uint16_t>(ses >> 16)};
    F80 r;
    switch (code & 0xFFu) {
    case 0: r = u.add(m, n); break;
    case 1: r = u.mul(m, n); break;
    case 4: r = u.add(m, n, true); break;
    case 6: r = u.div(m, n); break;
    case kX87FromF32: case kX87FromF64:
        r = (code & 0xFFu) == kX87FromF32 ? F80::from_f32(static_cast<uint32_t>(a)) : F80::from_f64(a);
        if (r.signalling()) u.raised = F80Unit::kInvalid, r.sig |= F80::kQuiet;
        break;
    case kX87ToF32: r.sig = u.to_f32(m); break;
    case kX87ToF64: r.sig = u.to_f64(m); break;
    case kX87ToInt: case kX87ToIntTruncated: r.sig = u.to_int(m, static_cast<uint32_t>(code >> 8), (code & 0xFFu) == kX87ToIntTruncated); break;
    case kX87Compare: case kX87CompareQuiet: r.sig = kFlags[static_cast<uint32_t>(u.compare(m, n, (code & 0xFFu) == kX87CompareQuiet))]; break;
    default: r = u.sqrt(m); break;
    }
    x.sw |= u.raised & X87::kReported;
    s->x87_high = r.se;
    return static_cast<uintptr_t>(r.sig);
}

uintptr_t JitCalls::rep_string(JitState* s, const void* insn) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    const Insn& in = *static_cast<const Insn*>(insn);
    i._pf_fault = false, i._region_changed = false;
    const uint32_t kind = in.op & 0xFEu;
    const bool compares = kind == 0xA6 || kind == 0xAE;
    if (compares) s->settle();
    if (in.rep && !(i._g.rflags & hw::kEflagsTf)) {
        const bool from = kind == 0xA4;
        const bool rev = (i._g.rflags & hw::kEflagsDf) != 0;
        const uint64_t mask = in.address == 8 ? ~0ull : in.address == 2 ? 0xFFFFull : 0xFFFFFFFFull;
        constexpr uint32_t kBatch = 65536;
        uint32_t left = kBatch;
        if (compares) {
            if (!rev && in.size <= 8) {
                while (left && (i._g.rcx & mask)) {
                    bool finished = false;
                    const uint32_t done = i.ram_scan_cmp(in, left, finished);
                    if (finished) return 1;
                    if (!done) break;
                    left -= done;
                }
                if (!(i._g.rcx & mask)) return 1;
                if (!left) return s->retry = 1, 0;
            }
        } else {
            while (left && (i._g.rcx & mask)) {
                uint32_t done = rev ? i.ram_run_rev(in, from, left) : i.ram_run(in, from, left);
                if (!done && !rev) done = i.plane_run(in, from, left);
                if (!done) break;
                left -= done;
            }
            if (!(i._g.rcx & mask)) return 1;
            if (!left) return s->retry = 1, 0;
        }
    }
    i._g.rip = 0;
    const bool ok = i.string(in);
    i._ok = true;
    const bool done = ok && i._g.rip == in.len;
    if (!done) return s->retry = 1, 0;
    if (i._last || i._region_changed || i._machine.stopped()) return s->retry = 0, 0;
    return 1;
}

uintptr_t JitCalls::sys_flow(JitState* s, const void* insn) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    const Insn& in = *static_cast<const Insn*>(insn);
    const uint8_t prev_mode = i._mode;
    const uint8_t prev_cpl = i._cpl;
    const JitShape prev_shape = i._shape;
    const uint64_t prev_cs_base = i._g.cs.base;
    s->settle();
    i._pf_fault = false, i._fault = false, i._last = false, i._region_changed = false;
    if (!i.attempt(in)) {
        s->retry = 1;
        return 0;
    }
    if (i._last || i._region_changed || i._machine.stopped() || (s->g.rflags & hw::kEflagsTf) || i._mode != prev_mode ||
        (i._mode != 8 && i._cpl != prev_cpl) || !(i._shape == prev_shape) || i._g.cs.base != prev_cs_base) {
        s->retry = 0;
        return 0;
    }
    if (i._mode == 8) {
        if constexpr (sizeof(uintptr_t) == 8) {
            s->dispatch_tag = i._cpl ? (uintptr_t{1} << 62) : uintptr_t{0};
        }
    }
    if (!i._linux_user) s->irq_pending = (i._machine.irq_pending() || i._cpu.lapic().pending() >= 0) ? 1u : 0u;
    return 1;
}

uintptr_t JitCalls::invlpg(JitState* s, uintptr_t seg, uintptr_t off) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    const bool prev_fault = i._fault;
    const uint64_t va = i.linear(static_cast<Seg>(seg), off, 1, false);
    const bool valid = i._ok;
    i._ok = true, i._fault = prev_fault;
    if (!valid) return 1; // non-canonical / out-of-limit INVLPG is architecturally a NOP
    const uint64_t inv = i._jit.counts().invalidations;
    const uint64_t vgen = i._jit.verified_gen();
    i.invlpg(va);
    return (i._jit.counts().invalidations == inv && i._jit.verified_gen() == vgen) ? 1u : 0u;
}

uintptr_t JitCalls::rdtsc(JitState* s) {
    s->free_x87();
    return static_cast<uintptr_t>(vrtl::rdtsc());
}

uintptr_t JitCalls::port_in(JitState* s, uintptr_t port, uintptr_t bytes) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    const uint16_t p = static_cast<uint16_t>(port);
    if (!i.ports_allowed() || p == kFirmwarePort || p == kVideoPort) return s->retry = 1, 0;
    uint32_t v = 0;
    const bool changed = i._machine.port_io(p, true, static_cast<uint32_t>(bytes), v);
    s->io_val = v;
    i._vga_device = Vga::has(p);
    i._device = i._vga_device || (i._machine.has_sound() && (Sb16::has(p) || Gus::has(p) || Dma::has(p)));
    if (changed) {
        i.flush_tlb();
        if (i._jit.has_code_bytes(Vga::kWindow, 0x50000u)) i._jit.invalidate_code();
        i.set_shape();
        return s->retry = 0, 0;
    }
    if (((s->g.rflags & hw::kEflagsIf) && i._machine.pic_pending()) || i._machine.take_poll_break()) {
        i._last = true;
        return s->retry = 0, 0;
    }
    if (!i._linux_user) s->irq_pending = (i._machine.irq_pending() || i._cpu.lapic().pending() >= 0) ? 1u : 0u;
    return 1;
}

uintptr_t JitCalls::port_out(JitState* s, uintptr_t port, uintptr_t val, uintptr_t bytes) {
    s->free_x87();
    Interpreter& i = *s->interpreter;
    const uint16_t p = static_cast<uint16_t>(port);
    if (!i.ports_allowed() || p == kFirmwarePort || p == kVideoPort) return s->retry = 1, 0;
    uint32_t v = static_cast<uint32_t>(val);
    const bool changed = i._machine.port_io(p, false, static_cast<uint32_t>(bytes), v);
    i._vga_device = Vga::has(p);
    i._device = i._vga_device || (i._machine.has_sound() && (Sb16::has(p) || Gus::has(p) || Dma::has(p)));
    if (changed) {
        i.flush_tlb();
        if (i._jit.has_code_bytes(Vga::kWindow, 0x50000u)) i._jit.invalidate_code();
        i.set_shape();
        return s->retry = 0, 0;
    }
    if (((s->g.rflags & hw::kEflagsIf) && i._machine.pic_pending()) || i._machine.take_poll_break()) {
        i._last = true;
        return s->retry = 0, 0;
    }
    if (!i._linux_user) s->irq_pending = (i._machine.irq_pending() || i._cpu.lapic().pending() >= 0) ? 1u : 0u;
    return 1;
}
#endif

} // namespace vrtl
