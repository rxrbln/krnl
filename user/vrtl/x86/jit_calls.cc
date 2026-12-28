// vrtl: the calls of translated code: slow accesses, flags and rare instructions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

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

constexpr uint64_t kPage = 1ull << JitState::kPageShift;

uintptr_t JitCalls::load(JitState* s, uintptr_t seg, uintptr_t offset, uintptr_t bytes) {
    Interpreter& i = *s->interpreter;
    i._pf_fault = false;
    s->failed = 0;
    const uint32_t n = static_cast<uint32_t>(bytes);
    const uint64_t va = i.linear(static_cast<Seg>(seg), offset, n, false);
    if (const Interpreter::Page* const p = i.planes(va, n, false)) {
        uint64_t v = 0;
        for (uint32_t b = 0; b < n; ++b) v |= uint64_t{p->planes->load(static_cast<uint32_t>(p->gpa + va % kPage - Vga::kWindow) + b)} << b * 8u;
        return static_cast<uintptr_t>(v);
    }
    const uint64_t v = i.load(va, n);
    s->failed = !i._ok;
    if (i._ok) i.fill(va);
    i._ok = true;
    return static_cast<uintptr_t>(v);
}

void JitCalls::store(JitState* s, uintptr_t seg, uintptr_t offset, uintptr_t bytes, uintptr_t v) {
    Interpreter& i = *s->interpreter;
    i._pf_fault = false;
    s->failed = 0;
    const uint32_t n = static_cast<uint32_t>(bytes);
    const uint64_t va = i.linear(static_cast<Seg>(seg), offset, n, true);
    if (const Interpreter::Page* const p = i.planes(va, n, true)) {
        p->planes->store_bytes(static_cast<uint32_t>(p->gpa + va % kPage - Vga::kWindow), n, v);
        return;
    }
    // The CPU would run the changed code from the next jump on.
    for (uint32_t done = 0; done < n && i._ok;) {
        const uint64_t cur = i._mode == 8 ? (va + done) : ((va + done) & 0xFFFFFFFFu);
        const Interpreter::Page* const p = i.page(cur, true);
        if (!p) break;
        const uint64_t at = cur % kPage;
        const uint32_t chunk = kPage - at < n - done ? static_cast<uint32_t>(kPage - at) : n - done;
        if (p->host) {
            const uint8_t* const src = reinterpret_cast<const uint8_t*>(&v) + done;
            if (memcmp(p->host + at, src, chunk) != 0 && i._jit.has_code_bytes(p->gpa + at, chunk) &&
                Jit::overlaps(*s->region, p->host + at, chunk))
                i._ok = false;
        }
        done += chunk;
    }
    if (i._ok) i.store(va, n, v);
    s->failed = !i._ok;
    if (i._ok) i.fill(va);
    i._ok = true;
}

uintptr_t JitCalls::condition(JitState* s, uintptr_t cc) {
    s->settle();
    return Alu{s->g.rflags, 4}.condition(static_cast<uint32_t>(cc));
}

uintptr_t JitCalls::step(JitState* s, const void* insn) {
    Interpreter& i = *s->interpreter;
    const Insn& in = *static_cast<const Insn*>(insn);
    const uint64_t next = s->g.rip + in.len;
    s->settle();
    i._region_changed = false;
    if (!i.attempt(in)) {
        s->retry = 1;
        return 0;
    }
    return s->g.rip == next && !i._last && !i._region_changed && !i._machine.stopped();
}

uintptr_t JitCalls::rep_string(JitState* s, const void* insn) {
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
            if (!rev && in.size == 1) {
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
    Interpreter& i = *s->interpreter;
    const Insn& in = *static_cast<const Insn*>(insn);
    const uint8_t prev_mode = i._mode;
    s->settle();
    i._pf_fault = false, i._fault = false, i._last = false, i._region_changed = false;
    if (!i.attempt(in)) {
        s->retry = 1;
        return 0;
    }
    if (i._last || i._region_changed || i._machine.stopped() || (s->g.rflags & hw::kEflagsTf) || i._mode != prev_mode) {
        s->retry = 0;
        return 0;
    }
    return 1;
}

uintptr_t JitCalls::invlpg(JitState* s, uintptr_t seg, uintptr_t off) {
    Interpreter& i = *s->interpreter;
    const uint64_t va = i.linear(static_cast<Seg>(seg), off, 1, false) & ~0xFFFull;
    i._ok = true;
    const uint32_t idx = JitState::line_index(static_cast<uint32_t>(va));
    if (i._pages[0][idx].va == va) i._pages[0][idx] = Interpreter::Page{};
    if (i._pages[1][idx].va == va) i._pages[1][idx] = Interpreter::Page{};
    if (i._mode == 8) {
        const uint32_t idx64 = JitState::line64_index(va);
        s->tlb64[0][idx64] = JitState::Line64{};
        s->tlb64[1][idx64] = JitState::Line64{};
    } else {
        s->tlb[0][idx] = JitState::Line{};
        s->tlb[1][idx] = JitState::Line{};
    }
    uint64_t old_gpa_pg = 0;
    if (i._jit.code_va_gpa(va, old_gpa_pg)) {
        uint64_t new_gpa = 0;
        const bool prev_sup = i._supervisor, prev_pf = i._pf_fault;
        i._supervisor = true;
        const bool ok = i.translate(va, false, new_gpa);
        i._supervisor = prev_sup, i._pf_fault = prev_pf;
        if (!ok || (new_gpa >> JitState::kPageShift) != old_gpa_pg) {
            i._jit.invalidate_page(old_gpa_pg << JitState::kPageShift);
            return 0;
        }
    }
    return 1;
}

uintptr_t JitCalls::rdtsc(JitState*) { return static_cast<uintptr_t>(vrtl::rdtsc()); }

uintptr_t JitCalls::port_in(JitState* s, uintptr_t port, uintptr_t bytes) {
    Interpreter& i = *s->interpreter;
    const uint16_t p = static_cast<uint16_t>(port);
    if (!i.ports_allowed() || p == kFirmwarePort || p == kVideoPort) return s->retry = 1, 0;
    uint32_t v = 0;
    const bool changed = i._machine.port_io(p, true, static_cast<uint32_t>(bytes), v);
    s->io_val = v;
    i._device = Vga::has(p) || (i._machine.has_sound() && (Sb16::has(p) || Gus::has(p) || Dma::has(p)));
    if (changed) {
        i.flush_tlb();
        if (i._jit.has_code_bytes(Vga::kWindow, 0x50000u)) i._jit.invalidate_code();
        return s->retry = 0, 0;
    }
    if (((s->g.rflags & hw::kEflagsIf) && i._machine.pic_pending()) || i._machine.take_poll_break()) {
        i._last = true;
        return s->retry = 0, 0;
    }
    return 1;
}

uintptr_t JitCalls::port_out(JitState* s, uintptr_t port, uintptr_t val, uintptr_t bytes) {
    Interpreter& i = *s->interpreter;
    const uint16_t p = static_cast<uint16_t>(port);
    if (!i.ports_allowed() || p == kFirmwarePort || p == kVideoPort) return s->retry = 1, 0;
    uint32_t v = static_cast<uint32_t>(val);
    const bool changed = i._machine.port_io(p, false, static_cast<uint32_t>(bytes), v);
    i._device = Vga::has(p) || (i._machine.has_sound() && (Sb16::has(p) || Gus::has(p) || Dma::has(p)));
    if (changed) {
        i.flush_tlb();
        if (i._jit.has_code_bytes(Vga::kWindow, 0x50000u)) i._jit.invalidate_code();
        return s->retry = 0, 0;
    }
    if (((s->g.rflags & hw::kEflagsIf) && i._machine.pic_pending()) || i._machine.take_poll_break()) {
        i._last = true;
        return s->retry = 0, 0;
    }
    return 1;
}

} // namespace vrtl
