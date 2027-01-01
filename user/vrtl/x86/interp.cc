// vrtl: interpreter for code that accesses memory of devices
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "interp.h"

#include "clock.h"
#include "libc/string.h"
#include "machine.h"
#include "x86_alu.h"

#include <algorithm>

namespace vrtl {

using namespace hw;

namespace {

constexpr uint32_t kAx = 0, kCx = 1, kDx = 2, kSp = 4, kBp = 5, kSi = 6, kDi = 7;

constexpr bool is_canonical(uint64_t va) { return static_cast<int64_t>(va << 16) >> 16 == static_cast<int64_t>(va); }
uint64_t low(uint32_t bytes) { return bytes == 8 ? ~0ull : (1ull << bytes * 8u) - 1u; }

#ifdef __SIZEOF_INT128__
uint64_t udiv128_64(uint64_t hi, uint64_t lo, uint64_t d, uint64_t& rem) {
    if (!hi) {
        rem = lo % d;
        return lo / d;
    }
    uint64_t q = 0, r = hi;
    for (uint32_t i = 0; i < 64; ++i) {
        const uint64_t carry = r >> 63;
        r = (r << 1) | (lo >> 63);
        lo <<= 1;
        q <<= 1;
        if (carry || r >= d) r -= d, q |= 1u;
    }
    rem = r;
    return q;
}
#endif

} // namespace

uint64_t& Interpreter::gpr(uint32_t n) {
    static constexpr uint8_t kMap[16] = {0, 2, 3, 1, 7, 6, 4, 5, 8, 9, 10, 11, 12, 13, 14, 15};
    return (&_g.rax)[kMap[n]];
}

uint64_t Interpreter::reg(uint32_t n, uint32_t bytes, bool rex) {
    if (bytes == 1 && !rex && n >= 4) return gpr(n - 4u) >> 8 & 0xFFu;
    return gpr(n) & low(bytes);
}

void Interpreter::set_reg(uint32_t n, uint32_t bytes, bool rex, uint64_t v) {
    const bool high = bytes == 1 && !rex && n >= 4;
    uint64_t& r = gpr(high ? n - 4u : n);
    if (high) r = (r & ~0xFF00ull) | (v & 0xFFu) << 8;
    else if (bytes >= 4) r = v & low(bytes);
    else r = (r & ~low(bytes)) | (v & low(bytes));
}

uint64_t Interpreter::offset(const Insn& in) {
    uint64_t a = static_cast<uint64_t>(in.disp);
    if (in.rip) a += _g.rip + in.len;
    if (in.base != kNoReg) a += gpr(in.base);
    if (in.index != kNoReg) a += gpr(in.index) << in.scale;
    return a & low(in.address);
}

Interpreter::Operand Interpreter::operand(const Insn& in, uint32_t bytes, bool write) {
    if (in.mod == 3) return {false, in.rm, 0};
    return {true, 0, linear(in.seg, offset(in), bytes, write)};
}

void Interpreter::push(uint32_t bytes, uint64_t v) {
    const uint64_t sp = (_g.rsp - bytes) & low(_stack);
    store(linear(kSs, sp, bytes, true), bytes, v);
    if (_ok) set_reg(kSp, _stack, true, sp);
}

uint64_t Interpreter::pop(uint32_t bytes) {
    const uint64_t sp = _g.rsp & low(_stack), v = load(linear(kSs, sp, bytes, false), bytes);
    if (_ok) set_reg(kSp, _stack, true, sp + bytes);
    return v;
}

void Interpreter::jump(uint64_t to, uint32_t bytes) {
    const uint64_t target = to & low(bytes);
    if (_mode == 8) {
        if (!_linux_user && !is_canonical(target)) {
            _ok = false;
            raise_fault(kVecGp, true, 0);
            return;
        }
        _g.rip = target;
        return;
    }
    _g.rip = target;
    if (_g.rip > _g.cs.limit) {
        _ok = false;
        if ((_g.cr0 & kCr0Pe) && !(_g.rflags & kEflagsVm)) raise_fault(kVecGp, true, 0);
    }
}

bool Interpreter::read_desc(uint16_t sel, abi::x86::VmSeg& out, bool system16, bool* not_present, uint64_t* raw) {
    if (not_present) *not_present = false;
    if ((sel & 0xFFFCu) == 0) {
        out = {sel, 0, 0, 0};
        return true;
    }
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        return _machine.firmware()->user_segment(sel, out);
    }
    if (_machine.firmware() && _machine.firmware()->protected_mode()) {
        if ((sel & 0xFFFCu) == 0x0040u) {
            out = {sel, static_cast<uint16_t>(kSegData16 | 0x60u), 0xFFFFu, 0x400u};
            return true;
        }
        return _machine.vm().decode_ldt(sel, out, not_present);
    }
    const bool use_ldt = (sel & 4u) != 0;
    if (use_ldt && (!(_g.ldtr.attrib & 0x80u) || (_g.ldtr.selector & 0xFFFCu) == 0)) return false;
    const abi::x86::VmSeg& tbl = use_ldt ? _g.ldtr : _g.gdtr;
    const uint32_t off = sel & 0xFFF8u;
    const bool lma = (_g.efer & kEferLma) != 0;
    const uint32_t need = system16 && lma ? 15u : 7u;
    if (off + need > tbl.limit) return false;
    const bool prev_sup = _supervisor, prev_ok = _ok;
    _supervisor = true, _ok = true;
    const uint64_t addr = lma ? (tbl.base + off) : ((tbl.base + off) & 0xFFFFFFFFu);
    const uint64_t d = load(addr, 8);
    const uint64_t hi = system16 && lma ? load(addr + 8u, 8) : 0;
    const bool ok = _ok;
    _supervisor = prev_sup, _ok = prev_ok;
    if (!ok) return false;
    uint64_t base = static_cast<uint32_t>((d >> 16 & 0xFFFFFFu) | (d >> 32 & 0xFF000000u));
    if (system16 && lma) base |= (hi & 0xFFFFFFFFull) << 32;
    uint32_t limit = static_cast<uint32_t>((d & 0xFFFFu) | ((d >> 32) & 0xF0000u));
    if (d & (1ull << 55)) limit = (limit << 12) | 0xFFFu;
    const uint16_t attrib = static_cast<uint16_t>((d >> 40 & 0xFFu) | (d >> 44 & 0xF00u));
    if (raw) *raw = d;
    out = {sel, attrib, limit, base};
    if (!(d & (1ull << 47))) {
        if (not_present) *not_present = true;
        return false; // not present
    }
    return true;
}

bool Interpreter::load_seg(Seg seg, uint16_t sel) {
    abi::x86::VmSeg* const s[] = {&_g.es, &_g.cs, &_g.ss, &_g.ds, &_g.fs, &_g.gs};
    abi::x86::VmSeg next{};
    if (_g.cr0 & kCr0Pe) {
        if (!_machine.vm().software()) return false;
        const bool lma = (_g.efer & kEferLma) != 0;
        const uint32_t cpl = (_g.cs.attrib >> 5) & 3u, rpl = sel & 3u, err = sel & 0xFFFCu;
        const bool null_sel = err == 0;
        if (seg == kCs && null_sel) return raise_fault(kVecGp, true, 0);
        if (seg == kSs && null_sel && (!lma || cpl == 3 || rpl != cpl)) return raise_fault(kVecGp, true, 0);
        if (_machine.firmware() && _machine.firmware()->linux_user() && _machine.firmware()->user_segment(sel, next)) {
            if (memcmp(&next, s[seg], sizeof(next)) == 0) return true;
            const uint8_t old_mode = _mode;
            *s[seg] = next;
            if (seg == kCs) {
                _mode = lma && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32) ? 4 : 2;
                if (_mode == 8) _stack = 8;
                if ((old_mode == 8) != (_mode == 8)) flush_tlb(false);
            }
            if (seg == kSs) _stack = _mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32) ? 4 : 2;
            if (_mode == 8) {
                if (_shape.mode != 8 || _shape.stack != 8) set_shape();
            } else {
                set_shape();
            }
            return true;
        }
        bool not_present = false;
        if (!read_desc(sel, next, false, &not_present)) {
            if (!not_present) return raise_fault(kVecGp, true, err);
        }
        const uint32_t dpl = (next.attrib >> 5) & 3u;
        const bool enforce_priv = guest_tables();
        if (seg == kCs) {
            if ((next.attrib & 0x18u) != 0x18u) return raise_fault(kVecGp, true, err);
            if (lma && (next.attrib & kSegLong) && (next.attrib & kSegDefault32)) return raise_fault(kVecGp, true, err);
            if (not_present) return raise_fault(11u, true, err); // #NP
            if (next.attrib & 4u) {
                // Conforming code segment retains current CPL (never elevates privilege to DPL).
                next.attrib = static_cast<uint16_t>((next.attrib & ~0x60u) | (cpl << 5));
                next.selector = static_cast<uint16_t>((sel & ~3u) | cpl);
            }
        } else if (seg == kSs) {
            if (!null_sel) {
                if ((next.attrib & 0x1Au) != 0x12u) return raise_fault(kVecGp, true, err);
                if (enforce_priv && (rpl != cpl || dpl != cpl)) return raise_fault(kVecGp, true, err);
                if (not_present) return raise_fault(12u, true, err); // #SS
            }
        } else if (!null_sel) {
            if ((next.attrib & 0x10u) != 0x10u || ((next.attrib & 8u) && !(next.attrib & 2u))) return raise_fault(kVecGp, true, err);
            if (enforce_priv && (!(next.attrib & 8u) || !(next.attrib & 4u)) && (cpl > dpl || rpl > dpl)) return raise_fault(kVecGp, true, err);
            if (not_present) return raise_fault(11u, true, err); // #NP
        }
        if (memcmp(&next, s[seg], sizeof(next)) == 0) return true;
        const uint8_t old_mode = _mode;
        *s[seg] = next;
        if (seg == kCs) {
            _mode = lma && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32) ? 4 : 2;
            if (_mode == 8) _stack = 8;
            if ((old_mode == 8) != (_mode == 8)) flush_tlb(false);
        }
        if (seg == kSs) _stack = _mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32) ? 4 : 2;
    } else {
        const bool unreal = seg != kCs && s[seg]->limit > 0xFFFFu;
        next = {sel, unreal ? s[seg]->attrib : static_cast<uint16_t>(seg == kCs ? kSegCode16 : kSegData16), unreal ? s[seg]->limit : 0xFFFFu, static_cast<uint64_t>(sel) << 4};
        if (memcmp(&next, s[seg], sizeof(next)) == 0) return true;
        *s[seg] = next;
        if (_shape.direct & 64u) {
            _state.segments[seg] = {static_cast<uint32_t>(next.base), 0xFFFDu, 0xFFFDu};
            _shape_cache.valid = false;
            if (seg == kCs) _state.dispatch_tag = _jit.dispatch_tag_for(static_cast<uint32_t>(_g.cs.base), _g.cs.limit, _shape);
            return true;
        }
    }
    if (_mode == 8) {
        if (_shape.mode != 8 || _shape.stack != 8) set_shape();
        return true;
    }
    if ((_g.cr0 & kCr0Pg) && seg != kCs && seg != kSs && _shape.mode == _mode) {
        const uint64_t limit = next.limit;
        const uint8_t old_flat = _shape.flat;
        _shape.flat = static_cast<uint8_t>(old_flat & ~(1u << seg));
        JitState::Segment& js = _state.segments[seg];
        js = jit_segment(seg, next);
        const bool flat = js.base == 0 && limit == 0xFFFFFFFFu && js.load_end && js.store_end;
        const uint8_t new_flat = flat ? static_cast<uint8_t>(old_flat | (1u << seg)) : static_cast<uint8_t>(old_flat & ~(1u << seg));
        _shape.flat = new_flat;
        _shape_cache.valid = false;
        if (new_flat != old_flat) _state.dispatch_tag = _jit.dispatch_tag_for(static_cast<uint32_t>(_g.cs.base), _g.cs.limit, _shape);
        return true;
    }
    const bool was_flat = (_g.cr0 & kCr0Pg) && _shape.mode == _mode && _shape.stack == _stack && (_shape.flat >> seg & 1u);
    const bool now_flat = (_g.cr0 & kCr0Pg) && next.base == 0 && next.limit == 0xFFFFFFFFu && (next.attrib & 0x80u) &&
                          ((next.attrib & 8u) ? (next.attrib & kSegDefault32) && (next.attrib & 2u) : !(next.attrib & 4u) && (next.attrib & 2u) && (seg != kSs || (next.attrib & kSegDefault32)));
    if (!(was_flat && now_flat)) set_shape();
    return true;
}

// A DOS extender can own the descriptor tables even with BIOS firmware installed.
bool Interpreter::guest_tables() const {
    auto* fw = _machine.firmware();
    return !fw || (!fw->protected_mode() && !fw->linux_user());
}

bool Interpreter::far_transfer(uint16_t sel, uint64_t ip, uint32_t bytes, uint64_t next, bool call) {
    abi::x86::VmSeg cs{};
    uint32_t cpl = 0;
    uint64_t gate = 0;
    if (!check_far_target(sel, ip, false, cs, cpl, call ? &gate : nullptr)) return false;
    if (gate) return call_gate(sel, gate, static_cast<uint32_t>(next));
    if (call) {
        push(bytes, _g.cs.selector);
        push(bytes, next & low(bytes));
        if (!_ok) return false;
    }
    if (!load_seg(kCs, cs.selector)) return false;
    _g.rip = ip;
    return true;
}

// Legacy 286/386 call gate. The descriptor supplies the destination and frame width.
bool Interpreter::call_gate(uint16_t sel, uint64_t gate, uint32_t next) {
    const uint32_t old_cpl = (_g.cs.attrib >> 5) & 3u;
    const uint32_t dpl = (gate >> 45) & 3u;
    if (old_cpl > dpl || (sel & 3u) > dpl) return raise_fault(kVecGp, true, sel & 0xfffcu);
    if (!(gate & (1ull << 47))) return raise_fault(11, true, sel & 0xfffcu);
    const bool gate32 = ((gate >> 40) & 0xfu) == 0xcu;
    const uint32_t width = gate32 ? 4u : 2u;
    const uint16_t target = (gate >> 16) & 0xfffcu;
    const uint32_t offset = gate32 ? static_cast<uint32_t>((gate & 0xffffu) | ((gate >> 32) & 0xffff0000u)) : static_cast<uint32_t>(gate & 0xffffu);
    abi::x86::VmSeg cs{};
    bool np = false;
    if (!target || (!read_desc(target, cs, false, &np) && !np)) return raise_fault(kVecGp, true, target);
    const uint32_t code_dpl = (cs.attrib >> 5) & 3u;
    if ((cs.attrib & 0x18u) != 0x18u || code_dpl > old_cpl) return raise_fault(kVecGp, true, target);
    if (np) return raise_fault(11, true, target);
    if (offset > cs.limit) return raise_fault(kVecGp, true, 0);

    const uint32_t cpl = cs.attrib & 4u ? old_cpl : code_dpl;
    const auto old_ss = _g.ss;
    const auto old_sp = _g.rsp;
    const auto old_stack = _stack;
    const bool prev = _supervisor;
    if (cpl < old_cpl) {
        // The TSS holds SS:(E)SP for each inner ring (286 TSS: 2+4*cpl, 386 TSS: 4+8*cpl).
        // Read the caller's parameters before switching stacks, with the caller's original access rights.
        const bool tss32 = (_g.tr.attrib & 0x8u) != 0;
        const uint32_t slot = tss32 ? (4u + 8u * cpl) : (2u + 4u * cpl);
        const uint32_t sp_bytes = tss32 ? 4u : 2u;
        if ((_g.tr.attrib & 0x95u) != 0x81u || slot + sp_bytes + 1u > _g.tr.limit)
            return raise_fault(10, true, _g.tr.selector & 0xfffcu);
        _supervisor = true;
        const uint32_t sp = static_cast<uint32_t>(load(static_cast<uint32_t>(_g.tr.base + slot), sp_bytes));
        const uint16_t ss = static_cast<uint16_t>(load(static_cast<uint32_t>(_g.tr.base + slot + sp_bytes), 2));
        _supervisor = prev;
        if (!_ok) return false;
        const uint32_t err = ss & 0xfffcu;
        abi::x86::VmSeg stack{};
        if (!err || (ss & 3u) != cpl || (!read_desc(ss, stack, false, &np) && !np) ||
            (stack.attrib & 0x1au) != 0x12u || ((stack.attrib >> 5) & 3u) != cpl)
            return raise_fault(10, true, err);
        if (np) return raise_fault(12, true, err);
        uint32_t args[31];
        const uint32_t count = (gate >> 32) & 31u;
        for (uint32_t i = 0; i < count; ++i) {
            args[i] = static_cast<uint32_t>(load(linear(kSs, (old_sp + width * i) & low(old_stack), width, false), width));
            if (!_ok) return false;
        }
        _g.ss = stack;
        _stack = stack.attrib & kSegDefault32 ? 4 : 2;
        _g.rsp = sp;
        _supervisor = cpl < 3;
        push(width, old_ss.selector);
        push(width, old_sp);
        for (uint32_t i = count; i; --i) push(width, args[i - 1]);
    }
    push(width, _g.cs.selector);
    push(width, next);
    _supervisor = prev;
    if (!_ok) {
        _g.ss = old_ss;
        _g.rsp = old_sp;
        _stack = old_stack;
        return false;
    }
    _g.cs = cs;
    _g.cs.selector = target | cpl;
    _g.cs.attrib = static_cast<uint16_t>((cs.attrib & ~0x60u) | (cpl << 5));
    _g.rip = offset;
    _mode = cs.attrib & kSegDefault32 ? 4 : 2;
    update_cpl();
    set_shape();
    return true;
}

bool Interpreter::check_far_target(uint16_t to_cs, uint64_t to_ip, bool is_ret, abi::x86::VmSeg& cs_desc, uint32_t& new_cpl, uint64_t* gate) {
    const uint32_t old_cpl = (_g.cr0 & kCr0Pe) ? ((_g.cs.attrib >> 5) & 3u) : 0u;
    new_cpl = old_cpl;
    if (!(_g.cr0 & kCr0Pe)) {
        cs_desc = {to_cs, kSegCode16, 0xFFFFu, static_cast<uint64_t>(to_cs) << 4};
        if (to_ip > 0xFFFFu) return raise_fault(kVecGp, true, 0);
        return true;
    }
    const uint32_t err = to_cs & 0xFFFCu;
    if (err == 0) return raise_fault(kVecGp, true, 0);
    bool not_present = false;
    uint64_t raw = 0;
    if (!read_desc(to_cs, cs_desc, false, &not_present, &raw)) {
        if (!not_present) return raise_fault(kVecGp, true, err);
    }
    if (gate && guest_tables() && !(_g.efer & kEferLma) && !(_g.rflags & kEflagsVm) && (cs_desc.attrib & 0x17u) == 0x04u) {
        *gate = raw;
        return true;
    }
    if ((cs_desc.attrib & 0x18u) != 0x18u) return raise_fault(kVecGp, true, err);
    const bool lma = (_g.efer & kEferLma) != 0;
    if (lma && (cs_desc.attrib & kSegLong) && (cs_desc.attrib & kSegDefault32)) return raise_fault(kVecGp, true, err);
    const uint32_t rpl = to_cs & 3u, dpl = (cs_desc.attrib >> 5) & 3u;
    const bool conforming = (cs_desc.attrib & 4u) != 0;
    if (guest_tables()) {
        if (is_ret) {
            if (rpl < old_cpl) return raise_fault(kVecGp, true, err); // cannot return to more privileged ring
            if (conforming ? dpl > rpl : dpl != rpl) return raise_fault(kVecGp, true, err);
            new_cpl = rpl;
        } else {
            if (conforming ? dpl > old_cpl : (rpl > old_cpl || dpl != old_cpl)) return raise_fault(kVecGp, true, err);
            new_cpl = old_cpl;
        }
    } else if (is_ret) {
        new_cpl = rpl > old_cpl ? rpl : old_cpl;
    }
    if (not_present) return raise_fault(11u, true, err); // #NP
    const bool target64 = lma && (cs_desc.attrib & kSegLong);
    if (target64) {
        if (!is_canonical(to_ip)) return raise_fault(kVecGp, true, 0);
    } else if (to_ip > cs_desc.limit) {
        return raise_fault(kVecGp, true, 0);
    }
    cs_desc.selector = static_cast<uint16_t>((to_cs & ~3u) | new_cpl);
    cs_desc.attrib = static_cast<uint16_t>((cs_desc.attrib & ~0x60u) | (new_cpl << 5));
    return true;
}

void Interpreter::clear_priv_data_segs(uint32_t new_cpl) {
    abi::x86::VmSeg* const dsegs[] = {&_g.es, &_g.ds, &_g.fs, &_g.gs};
    for (abi::x86::VmSeg* s : dsegs) {
        if ((s->selector & 0xFFFCu) == 0) continue;
        const bool non_conf = !(s->attrib & 8u) || !(s->attrib & 4u);
        if (non_conf && ((s->attrib >> 5) & 3u) < new_cpl) *s = {0, 0, 0, 0};
    }
}

bool Interpreter::raise_fault(uint32_t vec, bool has_err, uint32_t err) {
    if (!_machine.vm().software()) return false;
    if (_machine.firmware() && _machine.firmware()->linux_user()) {
        _fault = true, _fault_vec = vec, _fault_has_err = has_err, _fault_err = err;
        return false;
    }
    if (!(_g.cr0 & kCr0Pe) && has_err) return false;
    _fault = true, _fault_vec = vec, _fault_has_err = has_err, _fault_err = err;
    return false;
}

bool Interpreter::deliver_pm(uint32_t vec, bool has_err, uint32_t err, uint64_t ret_ip, bool soft_int) {
    if (_g.efer & kEferLma) {
        if (vec * 16u + 15u > _g.idtr.limit) return false;
        const bool prev_sup = _supervisor;
        _supervisor = true, _ok = true;
        const uint64_t lo = load(_g.idtr.base + vec * 16u, 8);
        const uint64_t hi = load(_g.idtr.base + vec * 16u + 8u, 8);
        if (!_ok) return _supervisor = prev_sup, false;
        const uint32_t old_cpl = (_g.cs.attrib >> 5) & 3u;
        const uint32_t gate_dpl = static_cast<uint32_t>((lo >> 45) & 3u);
        if (soft_int && old_cpl > gate_dpl) {
            _supervisor = prev_sup;
            return raise_fault(kVecGp, true, vec * 8u + 2u);
        }
        if (!(lo & (1ull << 47))) return _supervisor = prev_sup, false;
        const uint32_t type = static_cast<uint32_t>(lo >> 40 & 0xFu);
        if (type != 0xEu && type != 0xFu) return _supervisor = prev_sup, false;
        const uint16_t to_cs = static_cast<uint16_t>(lo >> 16);
        const uint64_t to_ip = (lo & 0xFFFFu) | ((lo >> 32) & 0xFFFF0000ull) | (hi << 32);
        if (!is_canonical(to_ip)) return _supervisor = prev_sup, false;
        const uint32_t ist = static_cast<uint32_t>(lo >> 32 & 7u);
        abi::x86::VmSeg cs_desc{};
        if (!read_desc(to_cs, cs_desc) || (cs_desc.attrib & 0x18u) != 0x18u || !(cs_desc.attrib & kSegLong)) return _supervisor = prev_sup, false;
        const uint32_t new_cpl = (cs_desc.attrib & 4u) ? old_cpl : ((cs_desc.attrib >> 5) & 3u);
        if (new_cpl > old_cpl) return _supervisor = prev_sup, false;
        const abi::x86::VmSeg old_ss_seg = _g.ss;
        const uint16_t old_ss = _g.ss.selector, old_cs = _g.cs.selector;
        const uint64_t old_sp = _g.rsp, old_flags = _g.rflags;
        uint64_t new_sp = old_sp;
        if (ist > 0) {
            const uint32_t tss_off = 36u + (ist - 1u) * 8u;
            if (tss_off + 7u > _g.tr.limit) return _supervisor = prev_sup, false;
            new_sp = load(_g.tr.base + tss_off, 8);
        } else if (new_cpl < old_cpl) {
            const uint32_t tss_off = 4u + new_cpl * 8u;
            if (tss_off + 7u > _g.tr.limit) return _supervisor = prev_sup, false;
            new_sp = load(_g.tr.base + tss_off, 8);
        }
        if (!_ok) return _supervisor = prev_sup, false;
        new_sp &= ~0xFull;
        const uint8_t prev_mode = _mode, prev_stack = _stack;
        _mode = 8, _stack = 8;
        if (prev_mode != 8) flush_tlb(false);
        _g.rsp = new_sp;
        if (new_cpl < old_cpl || ist > 0) _g.ss = {0, static_cast<uint16_t>(new_cpl << 5), 0xFFFFFFFFu, 0};
        push(8, old_ss);
        push(8, old_sp);
        push(8, old_flags);
        push(8, old_cs);
        push(8, ret_ip);
        if (has_err) push(8, err);
        const bool ok = _ok;
        _supervisor = prev_sup;
        if (!ok) {
            _g.ss = old_ss_seg, _g.rsp = old_sp, _mode = prev_mode, _stack = prev_stack;
            if (prev_mode != 8) flush_tlb(false);
            return false;
        }
        _g.cs = cs_desc;
        _g.cs.selector = static_cast<uint16_t>((to_cs & ~3u) | new_cpl);
        _g.cs.attrib = static_cast<uint16_t>((cs_desc.attrib & ~0x60u) | (new_cpl << 5));
        _g.rip = to_ip;
        _g.rflags &= ~(kEflagsTf | kEflagsNt | kEflagsVm | kEflagsRf | (type == 0xEu ? kEflagsIf : 0u));
        const uint8_t prev_cpl = _cpl;
        if (new_cpl != old_cpl) update_cpl();
        if (prev_mode != 8 || prev_stack != 8 || _shape.mode != 8 || _cpl != prev_cpl) set_shape();
        return true;
    }
    if (vec * 8u + 7u > _g.idtr.limit) return false;
    const bool prev_sup = _supervisor;
    _supervisor = true, _ok = true;
    const uint64_t gate = load((_g.idtr.base + vec * 8u) & 0xFFFFFFFFu, 8);
    if (!_ok) return _supervisor = prev_sup, false;
    const uint32_t old_cpl = (_g.cs.attrib >> 5) & 3u;
    const uint32_t gate_dpl = static_cast<uint32_t>((gate >> 45) & 3u);
    if (soft_int && old_cpl > gate_dpl) {
        _supervisor = prev_sup;
        return raise_fault(kVecGp, true, vec * 8u + 2u);
    }
    if (!(gate & (1ull << 47))) return _supervisor = prev_sup, false;
    const uint32_t type = static_cast<uint32_t>(gate >> 40 & 0xFu);
    if (type != 0xEu && type != 0xFu && type != 0x6u && type != 0x7u) return _supervisor = prev_sup, false;
    const uint16_t to_cs = static_cast<uint16_t>(gate >> 16);
    const uint32_t gate_bytes = (type & 8u) ? 4u : 2u;
    const uint32_t to_ip = gate_bytes == 4u ? static_cast<uint32_t>((gate & 0xFFFFu) | ((gate >> 32) & 0xFFFF0000u)) : static_cast<uint32_t>(gate & 0xFFFFu);
    abi::x86::VmSeg cs_desc{};
    if (!read_desc(to_cs, cs_desc) || (cs_desc.attrib & 0x18u) != 0x18u) return _supervisor = prev_sup, false;
    const uint32_t new_cpl = (cs_desc.attrib & 4u) ? old_cpl : ((cs_desc.attrib >> 5) & 3u);
    if (new_cpl > old_cpl) return _supervisor = prev_sup, false;
    const abi::x86::VmSeg old_ss_seg = _g.ss;
    const uint8_t prev_stack = _stack;
    const uint16_t old_ss = _g.ss.selector, old_cs = _g.cs.selector;
    const uint64_t old_sp = _g.rsp, old_flags = _g.rflags;
    if (new_cpl < old_cpl) {
        const bool tss32 = (_g.tr.attrib & 0x8u) != 0;
        const uint32_t tss_off = tss32 ? (4u + new_cpl * 8u) : (2u + new_cpl * 4u);
        const uint32_t sp_bytes = tss32 ? 4u : 2u;
        if ((_g.tr.attrib & 0x95u) != 0x81u || tss_off + sp_bytes + 1u > _g.tr.limit) return _supervisor = prev_sup, false;
        const uint32_t esp0 = static_cast<uint32_t>(load((_g.tr.base + tss_off) & 0xFFFFFFFFu, sp_bytes));
        const uint16_t ss0 = static_cast<uint16_t>(load((_g.tr.base + tss_off + sp_bytes) & 0xFFFFFFFFu, 2));
        abi::x86::VmSeg ss_desc{};
        if (!_ok || (ss0 & 0xFFFCu) == 0 || (ss0 & 3u) != new_cpl || !read_desc(ss0, ss_desc) ||
            (ss_desc.attrib & 0x1Au) != 0x12u || ((ss_desc.attrib >> 5) & 3u) != new_cpl)
            return _supervisor = prev_sup, false;
        _g.ss = ss_desc;
        _g.ss.selector = static_cast<uint16_t>((ss0 & ~3u) | new_cpl);
        _stack = (_g.ss.attrib & kSegDefault32) ? 4 : 2;
        _g.rsp = esp0;
        push(gate_bytes, old_ss);
        push(gate_bytes, old_sp);
    }
    push(gate_bytes, old_flags);
    push(gate_bytes, old_cs);
    push(gate_bytes, ret_ip);
    if (has_err) push(gate_bytes, err);
    const bool ok = _ok;
    _supervisor = prev_sup;
    if (!ok) {
        _g.ss = old_ss_seg, _g.rsp = old_sp, _stack = prev_stack;
        return false;
    }
    const bool flat_same = (_g.cr0 & kCr0Pg) && _mode == 4 && _stack == 4 && (_shape.flat & 0x06u) == 0x06u &&
                           cs_desc.base == 0 && cs_desc.limit == 0xFFFFFFFFu && (cs_desc.attrib & kSegDefault32) &&
                           _g.ss.base == 0 && _g.ss.limit == 0xFFFFFFFFu && (_g.ss.attrib & kSegDefault32);
    _g.cs = cs_desc;
    _g.cs.selector = static_cast<uint16_t>((to_cs & ~3u) | new_cpl);
    _g.cs.attrib = static_cast<uint16_t>((cs_desc.attrib & ~0x60u) | (new_cpl << 5));
    _mode = (_g.cs.attrib & kSegDefault32) ? 4 : 2;
    _g.rip = to_ip;
    _g.rflags &= ~(kEflagsTf | kEflagsNt | kEflagsVm | ((type == 0xEu || type == 0x6u) ? kEflagsIf : 0u));
    const uint8_t prev_cpl = _cpl;
    if (new_cpl != old_cpl) update_cpl();
    if (!flat_same || _cpl != prev_cpl) set_shape();
    return true;
}

bool Interpreter::deliver_event(uint32_t vector, bool has_err, uint32_t err) {
    if (!_cpu.get_regs(_g)) return false;
    _linux_user = _machine.firmware() && _machine.firmware()->linux_user();
    _mode = (_g.efer & kEferLma) && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32) ? 4 : 2;
    _stack = _mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32) ? 4 : 2;
    if (_pages[0].empty() || !_state.tlb_ready || _state.tlb_is64 != ((_mode == 8) && (sizeof(uintptr_t) == 8))) flush();
    update_cpl();
    if (!deliver_pm(vector, has_err, err, _g.rip)) return false;
    return _cpu.set_regs(_g);
}

void Interpreter::translate(bool on) { _hot = on ? (_machine.vm().software() ? kSoftHot : kHot) : 0; }

bool Interpreter::ports_allowed() const {
    if (!(_g.cr0 & kCr0Pe) || (_machine.vm().software() && !guest_tables())) return true;
    return !(_g.rflags & kEflagsVm) && (_g.ss.attrib >> 5 & 3u) <= (_g.rflags >> 12 & 3u);
}

bool Interpreter::port(const Insn& in, uint16_t port, bool input) {
    if (!ports_allowed()) return raise_fault(kVecGp, true, 0);
    if (port == kFirmwarePort && !input && _machine.firmware()) return false;
    uint32_t v = static_cast<uint32_t>(_g.rax & low(in.size));
    if (port == kVideoPort && !input && _machine.firmware()) {
        _machine.firmware()->video_service(_machine, _g, static_cast<uint8_t>(v));
        flush_tlb();
        if (_jit.has_code_bytes(Vga::kWindow, Vbe::kBank)) _jit.invalidate_code();
        set_shape();
        _region_changed = true;
        return true;
    }
    if (_machine.port_io(port, input, in.size, v)) {
        flush_tlb();
        if (_jit.has_code_bytes(Vga::kWindow, 0x50000u)) _jit.invalidate_code();
        set_shape();
        _region_changed = true;
    }
    if (input) set_reg(kAx, in.size, true, v);
    _vga_device = Vga::has(port);
    _device = _vga_device || (_machine.has_sound() && (Sb16::has(port) || Gus::has(port) || Dma::has(port)));
    if (((_g.rflags & kEflagsIf) && _machine.pic_pending()) || _machine.take_poll_break()) _last = true;
    return true;
}

constexpr uint64_t kPage = 1ull << JitState::kPageShift;

// Rounds of REP STOS or MOVS upwards into the VGA's planes, as far as source and target stay in their pages: how many it did.
// 0: none, the single rounds do it.
uint32_t Interpreter::plane_run(const Insn& in, bool from, uint32_t most) {
    const uint64_t si = _g.rsi & low(in.address), di = _g.rdi & low(in.address), target = linear(kEs, di, in.size, true);
    const Page* const t = _ok ? page(target, true) : nullptr;
    uint64_t n = std::min<uint64_t>({_g.rcx & low(in.address), (kPage - target % kPage) / in.size, most});
    if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - di) / in.size + 1u);
    const uint64_t source = from && t ? linear(in.seg, si, in.size, false) : 0;
    const Page* const s = from && t && _ok ? page(source, false) : nullptr;
    if (s) {
        n = std::min<uint64_t>(n, (kPage - source % kPage) / in.size);
        if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - si) / in.size + 1u);
    }
    bool run = t && t->planes && n > 1 && (!from || (s && (s->host || s->planes)));
    if (run) { // the last round is within the segments, too
        (void)linear(kEs, di + (n - 1u) * in.size, in.size, true);
        if (from) (void)linear(in.seg, si + (n - 1u) * in.size, in.size, false);
        run = _ok;
    }
    _ok = true, _fault = false; // what fails does so again in a single round
    if (!run) return 0;
    const uint32_t to_at = static_cast<uint32_t>(t->gpa + target % kPage - Vga::kWindow), from_at = static_cast<uint32_t>(source % kPage);
    if (!from) {
        t->planes->store_fill(to_at, static_cast<uint32_t>(n), reg(kAx, in.size, true), in.size);
    } else if (s->host) {
        t->planes->store_copy(to_at, s->host + from_at, static_cast<uint32_t>(n * in.size));
    } else {
        t->planes->store_planes_copy(to_at, static_cast<uint32_t>(s->gpa - Vga::kWindow) + from_at, static_cast<uint32_t>(n * in.size), in.size);
    }
    _device = _vga_device = true;
    if (from) set_reg(kSi, in.address, true, si + n * in.size);
    set_reg(kDi, in.address, true, di + n * in.size);
    set_reg(kCx, in.address, true, _g.rcx - n);
    return static_cast<uint32_t>(n);
}

uint32_t Interpreter::ram_run(const Insn& in, bool from, uint32_t most) {
    const uint64_t si = _g.rsi & low(in.address), di = _g.rdi & low(in.address), target = linear(kEs, di, in.size, true);
    if (!_ok) return _ok = true, _fault = false, 0u;
    uint8_t* dst = nullptr;
    const uint8_t* src = nullptr;
    uint64_t dst_gpa = 0, n = 0;
    const bool linux_user = _machine.firmware() && _machine.firmware()->linux_user();
    if (linux_user) {
        const uint64_t arena = _machine.firmware()->user_arena_size();
        const uint64_t eff_dst = _mode == 8 ? target : static_cast<uint32_t>(target);
        if (eff_dst >= arena) return _ok = true, _fault = false, 0u;
        n = std::min<uint64_t>({_g.rcx & low(in.address), (arena - eff_dst) / in.size, most});
        if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - di) / in.size + 1u);
        if (from) {
            const uint64_t source = linear(in.seg, si, in.size, false);
            const uint64_t eff_src = _mode == 8 ? source : static_cast<uint32_t>(source);
            if (!_ok || eff_src >= arena) return _ok = true, _fault = false, 0u;
            n = std::min<uint64_t>(n, (arena - eff_src) / in.size);
            if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - si) / in.size + 1u);
            src = user_ptr(eff_src, static_cast<uint32_t>(n * in.size));
            if (!src) return _ok = true, _fault = false, 0u;
        }
        if (!n) return _ok = true, _fault = false, 0u;
        dst = user_ptr(eff_dst, static_cast<uint32_t>(n * in.size));
        if (!dst) return _ok = true, _fault = false, 0u;
        dst_gpa = eff_dst;
    } else if (!(_g.cr0 & kCr0Pg) && _state.direct_ram) {
        auto direct_end_of = [&](uint64_t va) -> uint64_t {
            if (_state.high_end && va >= 0x100000u && va < static_cast<uint64_t>(_state.high_end) + 3u)
                return static_cast<uint64_t>(_state.high_end) + 3u;
            if (_state.direct_end && va < static_cast<uint64_t>(_state.direct_end) + 3u)
                return static_cast<uint64_t>(_state.direct_end) + 3u;
            return 0u;
        };
        const uint64_t dst_end = direct_end_of(target);
        if (dst_end > target) {
            n = std::min<uint64_t>({_g.rcx & low(in.address), (dst_end - target) / in.size, most});
            if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - di) / in.size + 1u);
            uint64_t source = 0;
            if (from) {
                source = linear(in.seg, si, in.size, false);
                const uint64_t src_end = _ok ? direct_end_of(source) : 0u;
                if (!src_end || src_end <= source) {
                    n = 0;
                } else {
                    n = std::min<uint64_t>(n, (src_end - source) / in.size);
                    if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - si) / in.size + 1u);
                }
            }
            if (n) {
                (void)linear(kEs, di + (n - 1u) * in.size, in.size, true);
                if (from) (void)linear(in.seg, si + (n - 1u) * in.size, in.size, false);
                if (_ok) {
                    dst = _state.direct_ram + target;
                    dst_gpa = target;
                    if (from) src = _state.direct_ram + source;
                } else {
                    _ok = true, _fault = false;
                    n = 0;
                }
            } else {
                _ok = true, _fault = false;
            }
        }
    }
    if (!dst) {
        const Page* const t = page(target, true);
        if (!t || !t->host || !t->write) return _ok = true, _fault = false, 0u;
        const uint32_t to_at = static_cast<uint32_t>(target % kPage);
        dst = t->host + to_at;
        dst_gpa = t->gpa + to_at;
        n = std::min<uint64_t>({_g.rcx & low(in.address), (kPage - to_at) / in.size, most});
        if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - di) / in.size + 1u);
        if (from) {
            const uint64_t source = linear(in.seg, si, in.size, false);
            const Page* const s = _ok ? page(source, false) : nullptr;
            if (!s || !s->host) return _ok = true, _fault = false, 0u;
            const uint32_t from_at = static_cast<uint32_t>(source % kPage);
            src = s->host + from_at;
            n = std::min<uint64_t>(n, (kPage - from_at) / in.size);
            if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - si) / in.size + 1u);
        }
        if (!n) return _ok = true, _fault = false, 0u;
        (void)linear(kEs, di + (n - 1u) * in.size, in.size, true);
        if (from) (void)linear(in.seg, si + (n - 1u) * in.size, in.size, false);
        if (!_ok) return _ok = true, _fault = false, 0u;
    }
    const uint32_t bytes = static_cast<uint32_t>(n * in.size);
    if (_jit.has_code_bytes(dst_gpa, bytes)) return 0u;
    if (from) {
        if (n > 1 && dst > src && dst < src + bytes) return 0u; // forward overlapping copy repeats pattern
        memmove(dst, src, bytes);
    } else {
        const uint64_t val = reg(kAx, in.size, true);
        if (in.size == 1) {
            memset(dst, static_cast<int>(val & 0xFFu), bytes);
        } else if (in.size == 2) {
            const uint16_t v16 = static_cast<uint16_t>(val);
            if ((v16 & 0xFFu) == (v16 >> 8)) memset(dst, static_cast<int>(v16 & 0xFFu), bytes);
            else for (uint32_t i = 0; i < n; ++i) memcpy(dst + i * 2u, &v16, 2);
        } else if (in.size == 4) {
            const uint32_t v32 = static_cast<uint32_t>(val);
            if (v32 == (v32 & 0xFFu) * 0x01010101u) {
                memset(dst, static_cast<int>(v32 & 0xFFu), bytes);
            } else {
                const uint64_t v64 = (uint64_t{v32} << 32) | v32;
                uint32_t i = 0;
                for (; i + 1u < n; i += 2u) memcpy(dst + i * 4u, &v64, 8);
                if (i < n) memcpy(dst + i * 4u, &v32, 4);
            }
        } else {
            for (uint32_t i = 0; i < n; ++i) memcpy(dst + i * 8u, &val, 8);
        }
    }
    if (from) set_reg(kSi, in.address, true, si + bytes);
    set_reg(kDi, in.address, true, di + bytes);
    set_reg(kCx, in.address, true, _g.rcx - n);
    return static_cast<uint32_t>(n);
}

uint32_t Interpreter::ram_run_rev(const Insn& in, bool from, uint32_t most) {
    const uint64_t si = _g.rsi & low(in.address), di = _g.rdi & low(in.address), target = linear(kEs, di, in.size, true);
    if (!_ok) return _ok = true, _fault = false, 0u;
    uint8_t* dst_hi = nullptr;
    const uint8_t* src_hi = nullptr;
    uint64_t dst_gpa_hi = 0, n = 0;
    if (_linux_user) {
        const uint64_t arena = _machine.firmware()->user_arena_size();
        const uint64_t eff_dst = _mode == 8 ? target : static_cast<uint32_t>(target);
        if (eff_dst + in.size <= arena) {
            n = std::min<uint64_t>({_g.rcx & low(in.address), eff_dst / in.size + 1u, di / in.size + 1u, most});
            uint64_t eff_src = 0;
            if (from) {
                const uint64_t source = linear(in.seg, si, in.size, false);
                eff_src = _mode == 8 ? source : static_cast<uint32_t>(source);
                if (!_ok || eff_src + in.size > arena) n = 0;
                else n = std::min<uint64_t>({n, eff_src / in.size + 1u, si / in.size + 1u});
            }
            if (n > 1) {
                const uint32_t step_bytes = static_cast<uint32_t>((n - 1u) * in.size);
                uint8_t* const dlo = user_ptr(eff_dst - step_bytes, static_cast<uint32_t>(n * in.size));
                const uint8_t* const slo = from ? user_ptr(eff_src - step_bytes, static_cast<uint32_t>(n * in.size)) : nullptr;
                if (dlo && (!from || slo)) {
                    dst_hi = dlo + step_bytes;
                    dst_gpa_hi = eff_dst;
                    if (from) src_hi = slo + step_bytes;
                } else {
                    n = 0;
                }
            } else {
                _ok = true, _fault = false;
                n = 0;
            }
        }
    } else if (!(_g.cr0 & kCr0Pg) && _state.direct_ram) {
        auto direct_lo_of = [&](uint64_t va, uint64_t& lo_out) -> bool {
            if (_state.high_end && va >= 0x100000u && va + in.size <= static_cast<uint64_t>(_state.high_end) + 3u) {
                lo_out = 0x100000u;
                return true;
            }
            if (_state.direct_end && va + in.size <= static_cast<uint64_t>(_state.direct_end) + 3u) {
                lo_out = 0u;
                return true;
            }
            return false;
        };
        uint64_t dst_base = 0;
        if (direct_lo_of(target, dst_base)) {
            n = std::min<uint64_t>({_g.rcx & low(in.address), (target - dst_base) / in.size + 1u, di / in.size + 1u, most});
            uint64_t source = 0, src_base = 0;
            if (from) {
                source = linear(in.seg, si, in.size, false);
                if (!_ok || !direct_lo_of(source, src_base)) n = 0;
                else n = std::min<uint64_t>({n, (source - src_base) / in.size + 1u, si / in.size + 1u});
            }
            if (n > 1) {
                const uint32_t step_bytes = static_cast<uint32_t>((n - 1u) * in.size);
                (void)linear(kEs, di - step_bytes, in.size, true);
                if (from) (void)linear(in.seg, si - step_bytes, in.size, false);
                if (_ok) {
                    dst_hi = _state.direct_ram + target;
                    dst_gpa_hi = target;
                    if (from) src_hi = _state.direct_ram + source;
                } else {
                    _ok = true, _fault = false;
                    n = 0;
                }
            } else {
                _ok = true, _fault = false;
                n = 0;
            }
        }
    }
    if (!dst_hi) {
        const Page* const t = page(target, true);
        if (!t || !t->host || !t->write) return _ok = true, _fault = false, 0u;
        const uint32_t to_at = static_cast<uint32_t>(target % kPage);
        if (to_at + in.size > kPage) return _ok = true, _fault = false, 0u;
        dst_hi = t->host + to_at;
        dst_gpa_hi = t->gpa + to_at;
        n = std::min<uint64_t>({_g.rcx & low(in.address), to_at / in.size + 1u, di / in.size + 1u, most});
        if (from) {
            const uint64_t source = linear(in.seg, si, in.size, false);
            const Page* const s = _ok ? page(source, false) : nullptr;
            if (!s || !s->host) return _ok = true, _fault = false, 0u;
            const uint32_t from_at = static_cast<uint32_t>(source % kPage);
            if (from_at + in.size > kPage) return _ok = true, _fault = false, 0u;
            src_hi = s->host + from_at;
            n = std::min<uint64_t>({n, from_at / in.size + 1u, si / in.size + 1u});
        }
        if (n <= 1) return _ok = true, _fault = false, 0u;
        const uint32_t step_bytes = static_cast<uint32_t>((n - 1u) * in.size);
        (void)linear(kEs, di - step_bytes, in.size, true);
        if (from) (void)linear(in.seg, si - step_bytes, in.size, false);
        if (!_ok) return _ok = true, _fault = false, 0u;
    }
    const uint32_t step_bytes = static_cast<uint32_t>((n - 1u) * in.size);
    const uint32_t bytes = static_cast<uint32_t>(n * in.size);
    uint8_t* const dst_lo = dst_hi - step_bytes;
    const uint64_t dst_gpa_lo = dst_gpa_hi - step_bytes;
    if (_jit.has_code_bytes(dst_gpa_lo, bytes)) return 0u;
    if (from) {
        const uint8_t* const src_lo = src_hi - step_bytes;
        if (dst_lo < src_lo && dst_lo + bytes > src_lo) return 0u; // backward overlapping copy repeats pattern
        memmove(dst_lo, src_lo, bytes);
    } else {
        const uint64_t val = reg(kAx, in.size, true);
        if (in.size == 1) {
            memset(dst_lo, static_cast<int>(val & 0xFFu), bytes);
        } else if (in.size == 2) {
            const uint16_t v16 = static_cast<uint16_t>(val);
            if ((v16 & 0xFFu) == (v16 >> 8)) memset(dst_lo, static_cast<int>(v16 & 0xFFu), bytes);
            else for (uint32_t i = 0; i < n; ++i) memcpy(dst_lo + i * 2u, &v16, 2);
        } else if (in.size == 4) {
            const uint32_t v32 = static_cast<uint32_t>(val);
            if (v32 == (v32 & 0xFFu) * 0x01010101u) memset(dst_lo, static_cast<int>(v32 & 0xFFu), bytes);
            else for (uint32_t i = 0; i < n; ++i) memcpy(dst_lo + i * 4u, &v32, 4);
        } else {
            for (uint32_t i = 0; i < n; ++i) memcpy(dst_lo + i * 8u, &val, 8);
        }
    }
    if (from) set_reg(kSi, in.address, true, si - bytes);
    set_reg(kDi, in.address, true, di - bytes);
    set_reg(kCx, in.address, true, _g.rcx - n);
    return static_cast<uint32_t>(n);
}

uint32_t Interpreter::ram_scan_cmp(const Insn& in, uint32_t most, bool& finished) {
    finished = false;
    if (in.size != 1 && in.size != 2 && in.size != 4 && in.size != 8) return 0u;
    const bool is_cmps = (in.op & 0xFEu) == 0xA6;
    const uint64_t si = _g.rsi & low(in.address), di = _g.rdi & low(in.address), target = linear(kEs, di, in.size, false);
    if (!_ok) return _ok = true, _fault = false, 0u;
    const uint8_t* dst = nullptr;
    const uint8_t* src = nullptr;
    uint64_t n = 0;
    const bool linux_user = _machine.firmware() && _machine.firmware()->linux_user();
    if (linux_user) {
        const uint64_t arena = _machine.firmware()->user_arena_size();
        const uint64_t eff_dst = _mode == 8 ? target : static_cast<uint32_t>(target);
        if (eff_dst >= arena) return _ok = true, _fault = false, 0u;
        n = std::min<uint64_t>({_g.rcx & low(in.address), (arena - eff_dst) / in.size, most});
        if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - di) / in.size + 1u);
        if (is_cmps) {
            const uint64_t source = linear(in.seg, si, in.size, false);
            const uint64_t eff_src = _mode == 8 ? source : static_cast<uint32_t>(source);
            if (!_ok || eff_src >= arena) return _ok = true, _fault = false, 0u;
            n = std::min<uint64_t>(n, (arena - eff_src) / in.size);
            if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - si) / in.size + 1u);
            if (!n) return _ok = true, _fault = false, 0u;
            src = user_ptr(eff_src, static_cast<uint32_t>(n * in.size));
            if (!src) return _ok = true, _fault = false, 0u;
        }
        if (!n) return _ok = true, _fault = false, 0u;
        dst = user_ptr(eff_dst, static_cast<uint32_t>(n * in.size));
        if (!dst) return _ok = true, _fault = false, 0u;
    } else if (!(_g.cr0 & kCr0Pg) && _state.direct_ram) {
        auto direct_end_of = [&](uint64_t va) -> uint64_t {
            if (_state.high_end && va >= 0x100000u && va < static_cast<uint64_t>(_state.high_end) + 3u)
                return static_cast<uint64_t>(_state.high_end) + 3u;
            if (_state.direct_end && va < static_cast<uint64_t>(_state.direct_end) + 3u)
                return static_cast<uint64_t>(_state.direct_end) + 3u;
            return 0u;
        };
        const uint64_t dst_end = direct_end_of(target);
        if (dst_end > target) {
            n = std::min<uint64_t>({_g.rcx & low(in.address), (dst_end - target) / in.size, most});
            if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - di) / in.size + 1u);
            uint64_t source = 0;
            if (is_cmps) {
                source = linear(in.seg, si, in.size, false);
                const uint64_t src_end = _ok ? direct_end_of(source) : 0u;
                if (!src_end || src_end <= source) {
                    n = 0;
                } else {
                    n = std::min<uint64_t>(n, (src_end - source) / in.size);
                    if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - si) / in.size + 1u);
                }
            }
            if (n) {
                (void)linear(kEs, di + (n - 1u) * in.size, in.size, false);
                if (is_cmps) (void)linear(in.seg, si + (n - 1u) * in.size, in.size, false);
                if (_ok) {
                    dst = _state.direct_ram + target;
                    if (is_cmps) src = _state.direct_ram + source;
                } else {
                    _ok = true, _fault = false;
                    n = 0;
                }
            } else {
                _ok = true, _fault = false;
            }
        }
    }
    if (!dst) {
        const Page* const t = page(target, false);
        if (!t || !t->host) return _ok = true, _fault = false, 0u;
        const uint32_t to_at = static_cast<uint32_t>(target % kPage);
        dst = t->host + to_at;
        n = std::min<uint64_t>({_g.rcx & low(in.address), (kPage - to_at) / in.size, most});
        if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - di) / in.size + 1u);
        if (is_cmps) {
            const uint64_t source = linear(in.seg, si, in.size, false);
            const Page* const s = _ok ? page(source, false) : nullptr;
            if (!s || !s->host) return _ok = true, _fault = false, 0u;
            const uint32_t from_at = static_cast<uint32_t>(source % kPage);
            src = s->host + from_at;
            n = std::min<uint64_t>(n, (kPage - from_at) / in.size);
            if (in.address < 8) n = std::min<uint64_t>(n, (low(in.address) - si) / in.size + 1u);
        }
        if (!n) return _ok = true, _fault = false, 0u;
        (void)linear(kEs, di + (n - 1u) * in.size, in.size, false);
        if (is_cmps) (void)linear(in.seg, si + (n - 1u) * in.size, in.size, false);
        if (!_ok) return _ok = true, _fault = false, 0u;
    }

    const uint32_t len = static_cast<uint32_t>(n);
    uint32_t consumed = len;
    if (in.size == 1) {
        if (!is_cmps) { // SCASB
            const uint8_t al = static_cast<uint8_t>(_g.rax);
            if (in.rep == 0xF2) { // REPNE SCASB (strlen / memchr)
                if (const void* hit = memchr(dst, al, len)) {
                    consumed = static_cast<uint32_t>(static_cast<const uint8_t*>(hit) - dst) + 1u;
                    finished = true;
                }
            } else { // REPE SCASB
                for (uint32_t i = 0; i < len; ++i)
                    if (dst[i] != al) { consumed = i + 1u, finished = true; break; }
            }
            Alu{_g.rflags, 1}.sub(al, dst[consumed - 1u]);
        } else { // CMPSB
            if (in.rep == 0xF3) { // REPE CMPSB (memcmp)
                if (memcmp(src, dst, len) != 0) {
                    for (uint32_t i = 0; i < len; ++i)
                        if (src[i] != dst[i]) { consumed = i + 1u, finished = true; break; }
                }
            } else { // REPNE CMPSB
                for (uint32_t i = 0; i < len; ++i)
                    if (src[i] == dst[i]) { consumed = i + 1u, finished = true; break; }
            }
            Alu{_g.rflags, 1}.sub(src[consumed - 1u], dst[consumed - 1u]);
        }
    } else if (in.size == 2) {
        if (!is_cmps) { // SCASW
            const uint16_t ax = static_cast<uint16_t>(_g.rax);
            uint16_t last = 0;
            if (in.rep == 0xF2) {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&last, dst + i * 2u, 2);
                    if (last == ax) { consumed = i + 1u, finished = true; break; }
                }
            } else {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&last, dst + i * 2u, 2);
                    if (last != ax) { consumed = i + 1u, finished = true; break; }
                }
            }
            Alu{_g.rflags, 2}.sub(ax, last);
        } else { // CMPSW
            uint16_t sa = 0, db = 0;
            if (in.rep == 0xF3) {
                if (memcmp(src, dst, len * 2u) != 0) {
                    for (uint32_t i = 0; i < len; ++i) {
                        memcpy(&sa, src + i * 2u, 2), memcpy(&db, dst + i * 2u, 2);
                        if (sa != db) { consumed = i + 1u, finished = true; break; }
                    }
                } else {
                    memcpy(&sa, src + (len - 1u) * 2u, 2), memcpy(&db, dst + (len - 1u) * 2u, 2);
                }
            } else {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&sa, src + i * 2u, 2), memcpy(&db, dst + i * 2u, 2);
                    if (sa == db) { consumed = i + 1u, finished = true; break; }
                }
            }
            Alu{_g.rflags, 2}.sub(sa, db);
        }
    } else if (in.size == 4) { // size == 4
        if (!is_cmps) { // SCASD
            const uint32_t eax = static_cast<uint32_t>(_g.rax);
            uint32_t last = 0;
            if (in.rep == 0xF2) {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&last, dst + i * 4u, 4);
                    if (last == eax) { consumed = i + 1u, finished = true; break; }
                }
            } else {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&last, dst + i * 4u, 4);
                    if (last != eax) { consumed = i + 1u, finished = true; break; }
                }
            }
            Alu{_g.rflags, 4}.sub(eax, last);
        } else { // CMPSD
            uint32_t sa = 0, db = 0;
            if (in.rep == 0xF3) {
                if (memcmp(src, dst, len * 4u) != 0) {
                    for (uint32_t i = 0; i < len; ++i) {
                        memcpy(&sa, src + i * 4u, 4), memcpy(&db, dst + i * 4u, 4);
                        if (sa != db) { consumed = i + 1u, finished = true; break; }
                    }
                } else {
                    memcpy(&sa, src + (len - 1u) * 4u, 4), memcpy(&db, dst + (len - 1u) * 4u, 4);
                }
            } else {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&sa, src + i * 4u, 4), memcpy(&db, dst + i * 4u, 4);
                    if (sa == db) { consumed = i + 1u, finished = true; break; }
                }
            }
            Alu{_g.rflags, 4}.sub(sa, db);
        }
    } else { // size == 8
        if (!is_cmps) { // SCASQ
            const uint64_t rax = _g.rax;
            uint64_t last = 0;
            if (in.rep == 0xF2) {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&last, dst + size_t{i} * 8u, 8);
                    if (last == rax) { consumed = i + 1u, finished = true; break; }
                }
            } else {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&last, dst + size_t{i} * 8u, 8);
                    if (last != rax) { consumed = i + 1u, finished = true; break; }
                }
            }
            Alu{_g.rflags, 8}.sub(rax, last);
        } else { // CMPSQ
            uint64_t sa = 0, db = 0;
            if (in.rep == 0xF3) {
                if (memcmp(src, dst, size_t{len} * 8u) != 0) {
                    for (uint32_t i = 0; i < len; ++i) {
                        memcpy(&sa, src + size_t{i} * 8u, 8), memcpy(&db, dst + size_t{i} * 8u, 8);
                        if (sa != db) { consumed = i + 1u, finished = true; break; }
                    }
                } else {
                    memcpy(&sa, src + size_t{len - 1u} * 8u, 8), memcpy(&db, dst + size_t{len - 1u} * 8u, 8);
                }
            } else {
                for (uint32_t i = 0; i < len; ++i) {
                    memcpy(&sa, src + size_t{i} * 8u, 8), memcpy(&db, dst + size_t{i} * 8u, 8);
                    if (sa == db) { consumed = i + 1u, finished = true; break; }
                }
            }
            Alu{_g.rflags, 8}.sub(sa, db);
        }
    }
    const uint32_t bytes = consumed * in.size;
    if (is_cmps) set_reg(kSi, in.address, true, si + bytes);
    set_reg(kDi, in.address, true, di + bytes);
    set_reg(kCx, in.address, true, _g.rcx - consumed);
    return consumed;
}

// MOVS, CMPS, STOS, LODS and SCAS. Each round is complete: what stops one leaves the others done.
bool Interpreter::string(const Insn& in) {
    constexpr uint32_t kRounds = 4096;
    const uint32_t max_rounds = (_g.rflags & kEflagsTf) ? 1u : kRounds;
    const uint32_t kind = in.op & 0xFEu;
    const bool from = kind == 0xA4 || kind == 0xA6 || kind == 0xAC, to = kind != 0xAC, compares = kind == 0xA6 || kind == 0xAE;
    const uint64_t next = _g.rip + in.len, step = _g.rflags & kEflagsDf ? 0 - uint64_t{in.size} : in.size;
    Alu alu{_g.rflags, in.size};
    for (uint32_t round = 0;; ++round) {
        if (in.rep && (_g.rcx & low(in.address)) == 0) break;
        if (round >= max_rounds) return true;
        if (in.rep && to && max_rounds > 1u) {
            if (!compares) {
                if (!(_g.rflags & kEflagsDf)) {
                    if (const uint32_t done = ram_run(in, from, kRounds)) {
                        round += done - 1u;
                        continue;
                    }
                    if (const uint32_t done = plane_run(in, from, kRounds)) {
                        round += done - 1u;
                        continue;
                    }
                } else if (const uint32_t done = ram_run_rev(in, from, kRounds)) {
                    round += done - 1u;
                    continue;
                }
            } else if (!(_g.rflags & kEflagsDf) && in.size <= 8) {
                bool finished = false;
                if (const uint32_t done = ram_scan_cmp(in, kRounds, finished)) {
                    if (finished) break;
                    round += done - 1u;
                    continue;
                }
            }
        }
        const uint64_t si = _g.rsi & low(in.address), di = _g.rdi & low(in.address);
        const uint64_t source = from ? linear(in.seg, si, in.size, false) : 0, target = to ? linear(kEs, di, in.size, !compares) : 0;
        const uint64_t a = from ? load(source, in.size) : reg(kAx, in.size, true), b = compares ? load(target, in.size) : 0;
        if (to && !compares) store(target, in.size, a);
        if (!_ok) {
            _ok = round != 0;
            return _ok;
        }
        if (compares) alu.sub(a, b);
        if (kind == 0xAC) set_reg(kAx, in.size, true, a);
        if (from) set_reg(kSi, in.address, true, si + step);
        if (to) set_reg(kDi, in.address, true, di + step);
        if (!in.rep) break;
        set_reg(kCx, in.address, true, _g.rcx - 1u);
        if (compares && ((_g.rflags & kEflagsZf) != 0) != (in.rep == 0xF3)) break;
    }
    _g.rip = next;
    return true;
}

// INS and OUTS, by the same rules
bool Interpreter::string_io(const Insn& in) {
    constexpr uint32_t kRounds = 4096;
    const uint16_t port = static_cast<uint16_t>(_g.rdx);
    const bool input = !(in.op & 2u);
    const uint32_t n = in.size == 8 ? 4 : in.size;
    if (!ports_allowed()) return raise_fault(kVecGp, true, 0);
    if (_machine.firmware() && (port == kFirmwarePort || port == kVideoPort)) return false;
    const uint64_t next = _g.rip + in.len, step = _g.rflags & kEflagsDf ? 0 - uint64_t{n} : n;
    // Bulk fast path for REP OUTSB to VGA DAC data (0x3C9): copies palette bytes straight into _dac[].
    if (!input && in.rep && n == 1u && port == kVgaDacData && !(_g.rflags & (kEflagsDf | kEflagsTf))) {
        uint64_t rem = _g.rcx & low(in.address);
        if (rem > 1u) {
            uint64_t si = _g.rsi & low(in.address);
            uint32_t done_total = 0;
            while (rem > 0u && done_total < kRounds) {
                const uint64_t addr = linear(in.seg, si, 1u, false);
                if (!_ok) {
                    if (done_total != 0u) _ok = true, _fault = false;
                    return _ok;
                }
                const Page* const p = page(addr, false);
                if (!p || !p->host) break;
                const uint32_t off = static_cast<uint32_t>(addr % kPage);
                uint64_t chunk = std::min<uint64_t>({rem, kPage - off, uint64_t{kRounds - done_total}});
                if (in.address < 8) chunk = std::min<uint64_t>(chunk, low(in.address) - si + 1u);
                (void)linear(in.seg, si + chunk - 1u, 1u, false);
                if (!_ok) {
                    _ok = true, _fault = false;
                    break;
                }
                const uint32_t bytes = static_cast<uint32_t>(chunk);
                if (_machine.has_apic()) {
                    Guard guard(_machine.device_mutex());
                    _machine.vga().write_dac_bulk(p->host + off, bytes);
                } else {
                    _machine.vga().write_dac_bulk(p->host + off, bytes);
                }
                si = (si + bytes) & low(in.address);
                rem -= bytes;
                done_total += bytes;
                set_reg(kSi, in.address, true, si);
                set_reg(kCx, in.address, true, _g.rcx - bytes);
            }
            if (done_total > 0u) {
                _device = _vga_device = true;
                if (rem == 0u) _g.rip = next;
                return true;
            }
        }
    }
    const uint32_t index = input ? kDi : kSi;
    for (uint32_t round = 0;; ++round) {
        if (in.rep && (_g.rcx & low(in.address)) == 0) break;
        if (round == kRounds) return true;
        const uint64_t at = (input ? _g.rdi : _g.rsi) & low(in.address), address = linear(input ? kEs : in.seg, at, n, input);
        uint32_t v = 0;
        if (_ok) {
            if (input) (void)(page(address, true) && page(address + n - 1u, true));
            else v = static_cast<uint32_t>(load(address, n));
        }
        if (_ok) {
            if (_machine.port_io(port, input, n, v)) {
                flush_tlb();
                if (_jit.has_code_bytes(Vga::kWindow, 0x50000u)) _jit.invalidate_code();
                set_shape();
                _region_changed = true;
            }
            if (input) store(address, n, v);
        }
        if (!_ok) return _ok = round != 0;
        set_reg(index, in.address, true, at + step);
        if (!in.rep) break;
        set_reg(kCx, in.address, true, _g.rcx - 1u);
    }
    _g.rip = next, _device = _vga_device = Vga::has(port);
    return true;
}

// F6h and F7h: TEST, NOT, NEG, MUL, IMUL, DIV and IDIV
bool Interpreter::multiply(const Insn& in, const Operand& o) {
    const uint32_t n = in.size, which = in.reg & 7u;
    Alu alu{_g.rflags, n};
    const uint64_t v = get(o, n, in.rex);
    if (!_ok) return false;
    if (which < 2) return alu.logic(v & static_cast<uint64_t>(in.imm) & low(n)), true;
    if (which == 2) return put(o, n, in.rex, ~v), true;
    if (which == 3) return put(o, n, in.rex, alu.neg(v)), true;
    if (n == 8) {
#ifdef __SIZEOF_INT128__
        const uint64_t a = _g.rax;
        if (which == 4) {
            const unsigned __int128 r = static_cast<unsigned __int128>(a) * v;
            const uint64_t lo = static_cast<uint64_t>(r), hi = static_cast<uint64_t>(r >> 64);
            set_reg(kAx, 8, true, lo), set_reg(kDx, 8, true, hi);
            alu.product(hi != 0);
            return true;
        }
        if (which == 5) {
            const __int128 r = static_cast<__int128>(static_cast<int64_t>(a)) * static_cast<__int128>(static_cast<int64_t>(v));
            const uint64_t lo = static_cast<uint64_t>(r), hi = static_cast<uint64_t>(static_cast<unsigned __int128>(r) >> 64);
            set_reg(kAx, 8, true, lo), set_reg(kDx, 8, true, hi);
            alu.product(r != static_cast<__int128>(static_cast<int64_t>(lo)));
            return true;
        }
        if (v == 0) return raise_fault(0);
        if (which == 6) {
            if (_g.rdx >= v) return raise_fault(0);
            uint64_t rem = 0;
            const uint64_t q = udiv128_64(_g.rdx, a, v, rem);
            set_reg(kAx, 8, true, q), set_reg(kDx, 8, true, rem);
            return true;
        }
        const bool neg_num = static_cast<int64_t>(_g.rdx) < 0, neg_den = static_cast<int64_t>(v) < 0;
        const uint64_t ulo = neg_num ? (0ull - a) : a;
        const uint64_t uhi = neg_num ? (~_g.rdx + (ulo == 0 ? 1u : 0u)) : _g.rdx;
        const uint64_t ud = neg_den ? (0ull - v) : v;
        if (uhi >= ud) return raise_fault(0);
        uint64_t ur = 0;
        const uint64_t uq = udiv128_64(uhi, ulo, ud, ur);
        const bool neg_q = neg_num != neg_den;
        if (neg_q ? uq > (1ull << 63) : uq >= (1ull << 63)) return raise_fault(0);
        set_reg(kAx, 8, true, neg_q ? (0ull - uq) : uq);
        set_reg(kDx, 8, true, neg_num ? (0ull - ur) : ur);
        return true;
#else
        return false;
#endif
    }

    const uint32_t width = n * 8u;
    const uint64_t a = reg(kAx, n, true);
    auto set_pair = [&](uint64_t lower, uint64_t upper) {
        if (n == 1) return set_reg(kAx, 2, true, (lower & 0xFFu) | (upper & 0xFFu) << 8);
        set_reg(kAx, n, true, lower), set_reg(kDx, n, true, upper);
    };
    if (which < 6) {
        const uint64_t r = which == 4 ? a * v : static_cast<uint64_t>(extend(a, n) * extend(v, n)), upper = r >> width & low(n);
        const bool more = which == 4 ? upper != 0 : extend(r & low(n), n) != (n == 4 ? static_cast<int64_t>(r) : extend(r, n * 2u));
        set_pair(r, upper);
        alu.product(more);
        return true;
    }
    const uint64_t pair = n == 1 ? _g.rax & 0xFFFFu : reg(kDx, n, true) << width | a;
    if (v == 0) return raise_fault(0);
    if (which == 6) {
        if (pair / v > low(n)) return raise_fault(0);
        set_pair(pair / v, pair % v);
        return true;
    }
    const int64_t dividend = n == 4 ? static_cast<int64_t>(pair) : extend(pair, n * 2u), divisor = extend(v, n);
    if (dividend == INT64_MIN) return raise_fault(0); // its quotient never fits
    const int64_t q = dividend / divisor;
    if (q != extend(static_cast<uint64_t>(q), n)) return raise_fault(0);
    set_pair(static_cast<uint64_t>(q), static_cast<uint64_t>(dividend % divisor));
    return true;
}

bool Interpreter::step_0f(const Insn& in) {
    const uint32_t op = in.op & 0xFFu, n = in.size;
    const uint64_t next = _g.rip + in.len;
    if ((in.op & ~0xFFu) == kOp0F38) {
        if (op == 0xF0 || op == 0xF1) {
            if (in.rep == 0xF2) { // CRC32 (SSE4.2, Castagnoli 0x82F63B78)
                const uint32_t src_bytes = op == 0xF0 ? 1u : n;
                const uint32_t dst_bytes = n == 8 ? 8u : 4u;
                const uint64_t v = get(operand(in, src_bytes, false), src_bytes, in.rex);
                if (!_ok) return false;
                uint32_t crc = static_cast<uint32_t>(gpr(in.reg));
                for (uint32_t i = 0; i < src_bytes; ++i) {
                    crc ^= static_cast<uint8_t>(v >> (i * 8u));
                    for (uint32_t bit = 0; bit < 8; ++bit)
                        crc = (crc >> 1) ^ ((crc & 1u) ? 0x82F63B78u : 0u);
                }
                set_reg(in.reg, dst_bytes, in.rex, crc);
                if (_ok) _g.rip = next;
                return _ok;
            }
            if (in.rep != 0 || in.mod == 3 || (n != 2 && n != 4 && n != 8)) return false;
            auto bswap = [](uint64_t v, uint32_t bytes) -> uint64_t {
                return bytes == 2 ? __builtin_bswap16(static_cast<uint16_t>(v))
                     : bytes == 4 ? __builtin_bswap32(static_cast<uint32_t>(v))
                                  : __builtin_bswap64(v);
            };
            if (op == 0xF0) { // MOVBE r, m
                const uint64_t v = load(linear(in.seg, offset(in), n, false), n);
                if (!_ok) return false;
                set_reg(in.reg, n, in.rex, bswap(v, n));
            } else { // MOVBE m, r
                store(linear(in.seg, offset(in), n, true), n, bswap(reg(in.reg, n, in.rex), n));
            }
            if (_ok) _g.rip = next;
            return _ok;
        }
        if ((_g.cr0 & kCr0Ts) && !_machine.firmware()) return raise_fault(7);
        return step_sse_38(in);
    }
    if ((in.op & ~0xFFu) == kOp0F3A) {
        if ((_g.cr0 & kCr0Ts) && !_machine.firmware()) return raise_fault(7);
        return step_sse_3a(in);
    }
    Alu alu{_g.rflags, n};
    if ((op & 0xF0u) == 0x80) {
        alu.condition(op) ? jump(next + static_cast<uint64_t>(in.imm), n) : jump(next, _mode);
        return _ok;
    }
    if ((op & 0xF0u) == 0x90) {
        put(operand(in, 1, true), 1, in.rex, alu.condition(op));
    } else if ((op & 0xF0u) == 0x40) {
        const uint64_t v = get(operand(in, n, false), n, in.rex);
        if (!_ok) return false;
        if (alu.condition(op)) set_reg(in.reg, n, in.rex, v);
        else if (n == 4) set_reg(in.reg, n, in.rex, reg(in.reg, n, in.rex));
    } else if ((op & 0xF8u) == 0xC8) {
        const uint64_t v = gpr(in.rm);
        // Intel SDM: BSWAP with 16-bit operand size yields undefined result (zeroes low 16 bits on x86).
        set_reg(in.rm, n, true, n == 8 ? __builtin_bswap64(v) : n == 4 ? __builtin_bswap32(static_cast<uint32_t>(v)) : 0u);
    } else if ((op >= 0x10 && op <= 0x17) || (op >= 0x28 && op <= 0x2F) || (op >= 0x50 && op <= 0x77) ||
               op == 0x7C || op == 0x7D || op == 0x7E || op == 0x7F ||
               op == 0xC2 || op == 0xC4 || op == 0xC5 || op == 0xC6 || (op >= 0xD0 && op <= 0xFF)) {
        if (!_machine.firmware()) {
            if (_g.cr0 & 4u) return raise_fault(kVecUd); // CR0.EM -> #UD for SSE
            if (_g.cr0 & kCr0Ts) return raise_fault(7);
        }
        return step_sse(in);
    } else {
        switch (op) {
        case 0x00: { // SLDT / STR / LLDT / LTR / VERR / VERW
            if (!(_g.cr0 & kCr0Pe)) return false;
            const uint32_t sub = in.reg & 7u, bytes = in.mod == 3 ? n : 2;
            const uint32_t cpl = (_g.cs.attrib >> 5) & 3u;
            if (sub == 0 || sub == 1) { // SLDT / STR
                if (!_machine.vm().software() && !_machine.firmware()) return false;
                if (guest_tables() && cpl != 0 && (_g.cr4 & (1ull << 11))) return raise_fault(kVecGp, true, 0); // CR4.UMIP
                put(operand(in, bytes, true), bytes, in.rex, sub == 0 ? _g.ldtr.selector : _g.tr.selector);
                break;
            }
            if (!_machine.vm().software()) return false;
            if ((sub == 2 || sub == 3) && guest_tables() && cpl != 0) return raise_fault(kVecGp, true, 0);
            const uint16_t sel = static_cast<uint16_t>(get(operand(in, bytes, false), bytes, in.rex));
            if (!_ok) return false;
            if (sub == 2 || sub == 3) { // LLDT / LTR
                if (sel & 4u) return raise_fault(kVecGp, true, sel & 0xFFFCu); // TI must be 0 (GDT)
                abi::x86::VmSeg d{};
                if ((sel & 0xFFFCu) == 0) {
                    if (sub == 3) return raise_fault(kVecGp, true, 0);
                    _g.ldtr = {sel, 0, 0, 0};
                } else {
                    bool not_present = false;
                    const bool ok = read_desc(sel, d, true, &not_present);
                    const uint32_t dtype = d.attrib & 0x1Fu;
                    const bool valid_type = sub == 2 ? (dtype == 0x02u)
                                                     : (dtype == 0x09u || (!(_g.efer & kEferLma) && dtype == 0x01u));
                    if (!valid_type) return raise_fault(kVecGp, true, sel & 0xFFFCu);
                    if (not_present) return raise_fault(11, true, sel & 0xFFFCu); // #NP
                    if (!ok) return raise_fault(kVecGp, true, sel & 0xFFFCu);
                    if (sub == 2) _g.ldtr = d;
                    else {
                        d.attrib = static_cast<uint16_t>(d.attrib | 0x02u); // mark TSS busy per Intel SDM LTR
                        const uint64_t desc_addr = (_g.efer & kEferLma) ? (_g.gdtr.base + (sel & 0xFFF8u)) : ((_g.gdtr.base + (sel & 0xFFF8u)) & 0xFFFFFFFFu);
                        const bool prev_sup = _supervisor;
                        _supervisor = true;
                        const uint8_t type_byte = static_cast<uint8_t>(load(desc_addr + 5u, 1));
                        if (_ok) store(desc_addr + 5u, 1, type_byte | 0x02u);
                        _supervisor = prev_sup;
                        _g.tr = d;
                    }
                }
                break;
            }
            if (sub == 4 || sub == 5) { // VERR / VERW (Intel SDM: does not check P bit)
                abi::x86::VmSeg d{};
                bool np = false;
                const uint32_t rpl = sel & 3u;
                bool ok = (sel & 0xFFFCu) != 0 && (read_desc(sel, d, false, &np) || np) && (d.attrib & 0x10u) &&
                          (sub == 4 ? (!(d.attrib & 8u) || (d.attrib & 2u)) : (!(d.attrib & 8u) && (d.attrib & 2u)));
                if (ok && guest_tables()) {
                    const uint32_t dpl = (d.attrib >> 5) & 3u;
                    const bool conforming = (d.attrib & 0x1Cu) == 0x1Cu;
                    if (!conforming && (cpl > dpl || rpl > dpl)) ok = false;
                }
                alu.set(kEflagsZf, ok ? kEflagsZf : 0);
                break;
            }
            return false;
        }
        case 0x01: {
            const uint32_t sub = in.reg & 7u;
            const bool priv_ok = !(_g.cr0 & kCr0Pe) || !guest_tables() || ((_g.cs.attrib >> 5) & 3u) == 0;
            if (in.mod == 3 && sub == 7) {
                if ((in.rm & 7u) == 0 && _mode == 8) { // SWAPGS
                    if (!_machine.vm().software()) return false;
                    if (!priv_ok) return raise_fault(kVecGp, true, 0);
                    std::swap(_g.gs.base, _cpu.kernel_gs_base());
                    break;
                }
                if ((in.rm & 7u) == 1) { // RDTSCP
                    if (!priv_ok && (_g.cr4 & (1ull << 2))) return raise_fault(kVecGp, true, 0); // CR4.TSD
                    const uint64_t tsc = rdtsc();
                    set_reg(kAx, 4, true, tsc & 0xFFFFFFFFu);
                    set_reg(kDx, 4, true, tsc >> 32);
                    set_reg(kCx, 4, true, _cpu.tsc_aux() & 0xFFFFFFFFu);
                    break;
                }
                return false;
            }
            if (sub == 0 || sub == 1) { // SGDT / SIDT
                if (in.mod == 3) return false;
                if (!priv_ok && (_g.cr4 & (1ull << 11))) return raise_fault(kVecGp, true, 0); // CR4.UMIP
                const abi::x86::VmSeg& dt = sub == 0 ? _g.gdtr : _g.idtr;
                const uint32_t bsz = _mode == 8 ? 8u : 4u;
                const uint64_t va = linear(in.seg, offset(in), 2u + bsz, true);
                store(va, 2, dt.limit & 0xFFFFu);
                store(va + 2, bsz, _mode == 8 ? dt.base : (n == 2 ? (dt.base & 0x00FFFFFFu) : (dt.base & 0xFFFFFFFFu)));
                break;
            }
            if (sub == 2 || sub == 3) { // LGDT / LIDT
                if (in.mod == 3 || !_machine.vm().software()) return false;
                if (!priv_ok) return raise_fault(kVecGp, true, 0);
                const uint32_t bsz = _mode == 8 ? 8u : 4u;
                const uint64_t va = linear(in.seg, offset(in), 2u + bsz, false);
                const uint16_t lim = static_cast<uint16_t>(load(va, 2));
                const uint64_t base = load(va + 2, bsz);
                if (!_ok) return false;
                if (_mode == 8 && !is_canonical(base)) return raise_fault(kVecGp, true, 0);
                abi::x86::VmSeg& dt = sub == 2 ? _g.gdtr : _g.idtr;
                dt.limit = lim, dt.base = _mode == 8 ? base : (n == 2 ? (base & 0x00FFFFFFu) : (base & 0xFFFFFFFFu));
                break;
            }
            if (sub == 4) { // SMSW
                if (!priv_ok && (_g.cr4 & (1ull << 11))) return raise_fault(kVecGp, true, 0); // CR4.UMIP
                const uint32_t bytes = in.mod == 3 ? n : 2;
                put(operand(in, bytes, true), bytes, in.rex, _g.cr0 & 0xFFFFu);
                break;
            }
            if (sub == 6) { // LMSW
                if (!_machine.vm().software()) {
                    if (!(_machine.firmware() && !_machine.firmware()->linux_user())) return false;
                    break;
                }
                if (!priv_ok) return raise_fault(kVecGp, true, 0);
                const uint32_t bytes = in.mod == 3 ? n : 2;
                const uint64_t v = get(operand(in, bytes, false), bytes, in.rex);
                if (!_ok) return false;
                const uint64_t old_cr0 = _g.cr0;
                _g.cr0 = (_g.cr0 & ~0xFu) | (v & 0xFu) | (_g.cr0 & kCr0Pe);
                if ((old_cr0 ^ _g.cr0) & kCr0Pe) flush(), update_cpl();
                set_shape();
                break;
            }
            if (sub == 7) { // INVLPG
                if (in.mod == 3 || !_machine.vm().software()) return false;
                if (!priv_ok) return raise_fault(kVecGp, true, 0);
                const bool prev_fault = _fault;
                const uint64_t va = linear(in.seg, offset(in), 1, false);
                const bool valid = _ok;
                _ok = true, _fault = prev_fault;
                if (valid) invlpg(va); // non-canonical / out-of-limit INVLPG is architecturally a NOP
                break;
            }
            return false;
        }
        case 0x05: { // SYSCALL
            if (_mode == 8 && _machine.firmware() && _machine.firmware()->linux_user()) {
                _g.rip = next;
                const uint64_t prev_fs = _g.fs.base, prev_gs = _g.gs.base;
                const bool ok = _machine.firmware()->user_syscall(_machine, _g, true);
                if (_g.fs.base != prev_fs || _g.gs.base != prev_gs) _shape_cache.valid = false;
                if (_machine.stopped()) _last = true;
                return ok;
            }
            if (!_machine.vm().software() || !(_g.efer & kEferLma) || !(_g.efer & kEferSce)) return raise_fault(kVecUd);
            const uint64_t star = _cpu.star();
            const uint16_t cs_sel = static_cast<uint16_t>((star >> 32) & 0xFFFCu);
            const uint16_t ss_sel = static_cast<uint16_t>(cs_sel + 8u);
            _g.rcx = next;
            _g.r11 = _g.rflags;
            _g.rflags &= ~(_cpu.sfmask() | kEflagsRf);
            _g.cs = {cs_sel, kSegCode64, 0xFFFFFFFFu, 0};
            _g.ss = {ss_sel, kSegData32, 0xFFFFFFFFu, 0};
            _g.rip = (_mode == 8) ? _cpu.lstar() : _cpu.cstar();
            const bool mode_changed = _mode != 8 || _stack != 8;
            const bool tlb_changed = _mode != 8;
            _mode = 8, _stack = 8;
            if (tlb_changed) flush_tlb(false);
            const uint8_t prev_cpl = _cpl;
            update_cpl();
            if (mode_changed || _cpl != prev_cpl) set_shape();
            return true;
        }
        case 0x07: { // SYSRET
            if (!_machine.vm().software() || !(_g.efer & kEferLma) || !(_g.efer & kEferSce)) return raise_fault(kVecUd);
            if (((_g.cs.attrib >> 5) & 3u) != 0) return raise_fault(kVecGp, true, 0);
            const uint64_t star = _cpu.star();
            const uint16_t base = static_cast<uint16_t>(star >> 48);
            const bool ret64 = n == 8;
            if (ret64 && !is_canonical(_g.rcx)) return raise_fault(kVecGp, true, 0);
            const uint16_t cs_sel = static_cast<uint16_t>((ret64 ? base + 16u : base) | 3u);
            const uint16_t ss_sel = static_cast<uint16_t>((base + 8u) | 3u);
            const uint64_t old_flags = _g.rflags;
            _g.rip = ret64 ? _g.rcx : (_g.rcx & 0xFFFFFFFFu);
            _g.rflags = (_g.r11 & 0x3C7FD7ull) | kEflagsFixed;
            _g.cs = {cs_sel, static_cast<uint16_t>(ret64 ? 0x0AFBu : 0x0CFBu), 0xFFFFFFFFu, 0};
            _g.ss = {ss_sel, 0x0CF3u, 0xFFFFFFFFu, 0};
            const uint8_t new_mode = ret64 ? 8 : 4;
            const bool mode_changed = _mode != new_mode || _stack != new_mode;
            const bool tlb_changed = (_mode == 8) != (new_mode == 8);
            _mode = new_mode, _stack = new_mode;
            if (tlb_changed) flush_tlb(false);
            const uint8_t prev_cpl = _cpl;
            update_cpl();
            if (mode_changed || _cpl != prev_cpl) set_shape();
            if (!(old_flags & kEflagsIf) && (_g.rflags & kEflagsIf) && (_machine.irq_pending() || _cpu.lapic().pending() >= 0)) _last = true;
            return true;
        }
        case 0x02: case 0x03: { // LAR / LSL (Intel SDM: does not check P bit)
            if (!(_g.cr0 & kCr0Pe) || !_machine.vm().software()) return false;
            const uint32_t bytes = in.mod == 3 ? n : 2;
            const uint16_t sel = static_cast<uint16_t>(get(operand(in, bytes, false), bytes, in.rex));
            if (!_ok) return false;
            abi::x86::VmSeg d{};
            bool np = false;
            bool ok = (sel & 0xFFFCu) != 0 && (read_desc(sel, d, false, &np) || np);
            if (ok) {
                const uint32_t cpl = (_g.cs.attrib >> 5) & 3u, rpl = sel & 3u, dpl = (d.attrib >> 5) & 3u;
                if (d.attrib & 0x10u) {
                    const bool conforming = (d.attrib & 0x1Cu) == 0x1Cu;
                    if (guest_tables() && !conforming && (cpl > dpl || rpl > dpl)) ok = false;
                } else {
                    const uint32_t st = d.attrib & 0x0Fu;
                    const bool valid_sys = op == 0x02
                        ? (st == 1u || st == 2u || st == 3u || st == 4u || st == 5u || st == 9u || st == 11u || st == 12u)
                        : (st == 1u || st == 2u || st == 3u || st == 9u || st == 11u);
                    if (!valid_sys || (guest_tables() && (cpl > dpl || rpl > dpl))) ok = false;
                }
            }
            alu.set(kEflagsZf, ok ? kEflagsZf : 0);
            if (ok) set_reg(in.reg, n, in.rex, op == 0x02 ? (static_cast<uint32_t>(d.attrib & 0xFFu) << 8 | static_cast<uint32_t>(d.attrib & 0xF00u) << 12) : d.limit);
            break;
        }
        case 0x06: // CLTS
            if (!_machine.vm().software()) {
                if (!(_machine.firmware() && !_machine.firmware()->linux_user())) return false;
                break;
            }
            if ((_g.cr0 & kCr0Pe) && guest_tables() && ((_g.cs.attrib >> 5) & 3u) != 0) return raise_fault(kVecGp, true, 0);
            if (_g.cr0 & kCr0Ts) {
                _g.cr0 &= ~kCr0Ts;
                set_shape();
            }
            break;
        case 0x08: case 0x09: // INVD / WBINVD
            if (_machine.vm().software() && (_g.cr0 & kCr0Pe) && guest_tables() && ((_g.cs.attrib >> 5) & 3u) != 0)
                return raise_fault(kVecGp, true, 0);
            break;
        case 0x0D: // PREFETCHW
        case 0x18: case 0x19: case 0x1A: case 0x1B: case 0x1C: case 0x1D: case 0x1E: case 0x1F: // PREFETCH / NOP
            break;
        case 0xAE: { // FXSAVE / FXRSTOR / LDMXCSR / STMXCSR / CLFLUSH / LFENCE / MFENCE / SFENCE
            const uint32_t sub = in.reg & 7u;
            if (in.mod == 3) {
                if (sub >= 5) break; // LFENCE / MFENCE / SFENCE
                return raise_fault(kVecUd);
            }
            if (sub == 0 || sub == 1) { // FXSAVE / FXRSTOR
                if ((_g.cr0 & kCr0Ts) && !_machine.firmware()) return raise_fault(7);
                const uint64_t va = linear(in.seg, offset(in), 512, sub == 0);
                if (!_ok) return false;
                if ((va & 15u) != 0) return raise_fault(kVecGp, true, 0);
                if (sub == 0) {
                    if (!_linux_user && (va & 0xFFFu) + 512u > 4096u) {
                        const uint64_t end_va = _mode == 8 ? (va + 511u) : ((va + 511u) & 0xFFFFFFFFu);
                        if (!page(va, true) || !page(end_va, true)) return false;
                    }
                    uint8_t ftw = 0;
                    for (uint32_t i = 0; i < 8; ++i)
                        if (((_x87.tw >> (i * 2u)) & 3u) != 3u) ftw |= static_cast<uint8_t>(1u << i);
                    store(va + 0, 2, _x87.cw);
                    store(va + 2, 2, _x87.sw);
                    store(va + 4, 2, ftw);
                    store(va + 24, 4, _sse.mxcsr);
                    store(va + 28, 4, 0xFFFFu); // MXCSR_MASK
                    for (uint32_t i = 0; i < 8; ++i) {
                        uint64_t sig = 0;
                        uint16_t se = 0;
                        if (_x87.has_i64(i)) {
                            X87::i64_to_f80(_x87.reg_i64(i), sig, se);
                        } else {
                            uint64_t bits = 0;
                            const double dv = _x87.get(i);
                            memcpy(&bits, &dv, 8);
                            const uint16_t sign = static_cast<uint16_t>((bits >> 48) & 0x8000u);
                            const uint64_t exp64 = (bits >> 52) & 0x7FFu;
                            const uint64_t frac = bits & 0x000FFFFFFFFFFFFFull;
                            se = sign;
                            if (exp64 == 0) {
                                if (frac != 0) {
                                    int e = 16383 - 1022;
                                    uint64_t m = frac << 11;
                                    while ((m & (1ull << 63)) == 0) m <<= 1, --e;
                                    sig = m, se = static_cast<uint16_t>(sign | static_cast<uint16_t>(e));
                                }
                            } else if (exp64 == 0x7FFu) {
                                se = static_cast<uint16_t>(sign | 0x7FFFu);
                                sig = (1ull << 63) | (frac << 11);
                            } else {
                                se = static_cast<uint16_t>(sign | static_cast<uint16_t>(exp64 - 1023u + 16383u));
                                sig = (1ull << 63) | (frac << 11);
                            }
                        }
                        store(va + 32u + i * 16u, 8, sig);
                        store(va + 40u + i * 16u, 2, se);
                        store(va + 42u + i * 16u, 4, 0u);
                        store(va + 46u + i * 16u, 2, 0u);
                    }
                    const uint32_t nxmm = _mode == 8 ? 16u : 8u;
                    for (uint32_t i = 0; i < nxmm; ++i) {
                        store(va + 160u + i * 16u, 8, _sse.xmm[i][0]);
                        store(va + 168u + i * 16u, 8, _sse.xmm[i][1]);
                    }
                } else {
                    const uint16_t cw = static_cast<uint16_t>(load(va + 0, 2));
                    const uint16_t sw = static_cast<uint16_t>(load(va + 2, 2));
                    const uint8_t ftw = static_cast<uint8_t>(load(va + 4, 1));
                    const uint32_t mx = static_cast<uint32_t>(load(va + 24, 4));
                    uint64_t st_sig[8]{};
                    uint16_t st_se[8]{};
                    for (uint32_t i = 0; i < 8; ++i) {
                        st_sig[i] = load(va + 32u + i * 16u, 8);
                        st_se[i] = static_cast<uint16_t>(load(va + 40u + i * 16u, 2));
                    }
                    uint64_t xmm_tmp[16][2]{};
                    const uint32_t nxmm = _mode == 8 ? 16u : 8u;
                    for (uint32_t i = 0; i < nxmm; ++i) {
                        xmm_tmp[i][0] = load(va + 160u + i * 16u, 8);
                        xmm_tmp[i][1] = load(va + 168u + i * 16u, 8);
                    }
                    if (!_ok) return false;
                    if (mx & ~0xFFFFu) return raise_fault(kVecGp, true, 0);
                    _x87.cw = cw, _x87.sw = sw, _x87.i64_mask = 0, _sse.mxcsr = mx;
                    uint16_t tw = 0;
                    const uint32_t top = _x87.top();
                    for (uint32_t i = 0; i < 8; ++i) {
                        const uint64_t sig = st_sig[i];
                        const uint16_t se = st_se[i];
                        const bool sign = (se & 0x8000u) != 0;
                        const int exp = se & 0x7FFFu;
                        double dv = 0.0;
                        if (exp == 0 && sig == 0) {
                            dv = sign ? -0.0 : 0.0;
                        } else if (exp == 0x7FFF) {
                            const uint64_t raw = (sign ? (1ull << 63) : 0ull) | (0x7FFull << 52) | ((sig & 0x7FFFFFFFFFFFFFFFull) >> 11);
                            memcpy(&dv, &raw, 8);
                        } else {
                            const int e64 = (exp == 0 ? 1 : exp) - 16383 + 1023;
                            if (e64 >= 0x7FF) {
                                const uint64_t raw = (sign ? (1ull << 63) : 0ull) | (0x7FFull << 52);
                                memcpy(&dv, &raw, 8);
                            } else if (e64 <= 0) {
                                const int shift = 11 + (1 - e64);
                                const uint64_t frac = shift < 64 ? (sig >> shift) : 0ull;
                                const uint64_t raw = (sign ? (1ull << 63) : 0ull) | (frac & 0x000FFFFFFFFFFFFFull);
                                memcpy(&dv, &raw, 8);
                            } else {
                                const uint64_t raw = (sign ? (1ull << 63) : 0ull) | (static_cast<uint64_t>(e64) << 52) | ((sig >> 11) & 0x000FFFFFFFFFFFFFull);
                                memcpy(&dv, &raw, 8);
                            }
                        }
                        const uint32_t p = (top + i) & 7u;
                        int64_t iv = 0;
                        if ((ftw & (1u << p)) && X87::f80_to_i64(sig, se, iv)) _x87.set_i64_phys(p, iv);
                        else _x87.st[p] = dv;
                    }
                    for (uint32_t p = 0; p < 8; ++p) {
                        const uint16_t t = (ftw & (1u << p)) ? (_x87.has_i64_phys(p) ? (_x87.i64_phys(p) == 0 ? 1u : 0u) : X87::tag_for(_x87.st[p])) : 3u;
                        tw |= static_cast<uint16_t>(t << (p * 2u));
                    }
                    _x87.tw = tw;
                    for (uint32_t i = 0; i < nxmm; ++i) _sse.xmm[i][0] = xmm_tmp[i][0], _sse.xmm[i][1] = xmm_tmp[i][1];
                }
            } else if (sub == 2) { // LDMXCSR
                if (!_machine.firmware()) {
                    if (_g.cr0 & 4u) return raise_fault(kVecUd);
                    if (_g.cr0 & kCr0Ts) return raise_fault(7);
                }
                const uint32_t v = static_cast<uint32_t>(load(linear(in.seg, offset(in), 4, false), 4));
                if (!_ok) return false;
                if (v & ~0xFFFFu) return raise_fault(kVecGp, true, 0);
                _sse.mxcsr = v;
            } else if (sub == 3) { // STMXCSR
                if (!_machine.firmware()) {
                    if (_g.cr0 & 4u) return raise_fault(kVecUd);
                    if (_g.cr0 & kCr0Ts) return raise_fault(7);
                }
                store(linear(in.seg, offset(in), 4, true), 4, _sse.mxcsr);
            } else if (sub != 7) { // sub == 7 is CLFLUSH; others (XSAVE/XRSTOR/etc.) are unsupported
                return raise_fault(kVecUd);
            }
            break;
        }
        case 0x0B: case 0xB9: // UD2 / UD1
            return raise_fault(6);
        case 0x20: case 0x22: { // MOV r32/r64, CRx / MOV CRx, r32/r64
            const bool dos_dpmi = _machine.firmware() && !_machine.firmware()->linux_user();
            if (!_machine.vm().software() && !dos_dpmi) return false;
            if (_machine.vm().software() && guest_tables() && (_g.cr0 & kCr0Pe) && ((_g.cs.attrib >> 5) & 3u) != 0)
                return raise_fault(kVecGp, true, 0);
            const uint32_t cr = in.reg, cb = _mode == 8 ? 8u : 4u;
            if (op == 0x20) {
                uint64_t v = 0;
                if (cr == 0) v = _machine.vm().software() ? _g.cr0 : (_g.cr0 | kCr0Et);
                else if (cr == 2) v = _cr2;
                else if (cr == 3) v = _g.cr3;
                else if (cr == 4) v = _machine.vm().software() ? _g.cr4 : (_g.cr4 & ~uint64_t{4u}); // CR4.TSD=0 for DPMI RDTSC probes (e.g. CHKCPU)
                else if (cr == 8 && _mode == 8) v = _machine.has_apic() ? (_cpu.lapic().read(kApicTpr) >> 4) : 0u;
                else return _machine.vm().software() ? raise_fault(6) : false;
                set_reg(in.rm, cb, true, v);
            } else if (!_machine.vm().software()) {
                if (cr != 0 && cr != 2 && cr != 3 && cr != 4) return false;
                break; // keep DPMI host CR0/CR3/CR4 intact
            } else {
                const uint64_t v = reg(in.rm, cb, true), old_cr0 = _g.cr0, old_cr4 = _g.cr4;
                if (cr == 0) {
                    if (v >> 32) return raise_fault(kVecGp, true, 0);
                    if ((v & kCr0Pg) && !(v & kCr0Pe)) return raise_fault(kVecGp, true, 0);
                    if ((v & (1ull << 29)) && !(v & (1ull << 30))) return raise_fault(kVecGp, true, 0); // NW=1 with CD=0
                    if ((v & kCr0Pg) && (_g.efer & kEferLme) && !(_g.cr4 & kCr4Pae)) return raise_fault(kVecGp, true, 0);
                    if (!(v & kCr0Pg) && (_mode == 8 || (_g.cr4 & kCr4Pcide))) return raise_fault(kVecGp, true, 0);
                    _g.cr0 = (v & 0xFFFFFFFFu) | kCr0Et;
                    if ((_g.cr0 & kCr0Pg) && (_g.efer & kEferLme)) _g.efer |= kEferLma;
                    else if (!(_g.cr0 & kCr0Pg)) _g.efer &= ~kEferLma;
                    _mode = (_g.efer & kEferLma) && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32) ? 4 : 2;
                    _stack = _mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32) ? 4 : 2;
                    _tlb_efer = _g.efer;
                } else if (cr == 2) {
                    _cr2 = v;
                } else if (cr == 3) {
                    const uint64_t val = (_g.cr4 & kCr4Pcide) ? (v & ~(1ull << 63)) : v;
                    if (_mode == 8 && (val >> 52)) return raise_fault(kVecGp, true, 0);
                    _g.cr3 = _mode == 8 ? val : (val & 0xFFFFFFFFu);
                } else if (cr == 4) {
                    constexpr uint64_t kCr4Allowed = 0x00370FFFull; // VME..UMIP, FSGSBASE, PCIDE, OSXSAVE, SMEP, SMAP
                    if (v & ~kCr4Allowed) return raise_fault(kVecGp, true, 0);
                    if ((v & kCr4Pcide) && !(_g.efer & kEferLma)) return raise_fault(kVecGp, true, 0);
                    if ((old_cr4 & kCr4Pcide) && !(v & kCr4Pcide) && (_g.cr3 & 0xFFFu)) return raise_fault(kVecGp, true, 0);
                    if ((_g.efer & kEferLma) && !(v & kCr4Pae)) return raise_fault(kVecGp, true, 0);
                    _g.cr4 = v;
                } else if (cr == 8 && _mode == 8) {
                    if (v & ~0xFull) return raise_fault(kVecGp, true, 0);
                    if (_machine.has_apic()) _cpu.lapic().write(kApicTpr, static_cast<uint32_t>(v << 4));
                    break;
                } else {
                    return raise_fault(6);
                }
                auto recheck_code_vas = [&]() {
                    uint64_t stale[16]{};
                    uint32_t nstale = 0;
                    bool full = false;
                    const bool prev_sup = _supervisor, prev_pf = _pf_fault;
                    _supervisor = true;
                    for (const auto& [va_pg, old_gpas] : _jit.code_vas()) {
                        uint64_t gpa = 0;
                        const bool ok = translate(va_pg << JitState::kPageShift, false, gpa, nullptr, true);
                        const uint64_t cur_gpa_pg = gpa >> JitState::kPageShift;
                        for (const uint64_t old_gpa_pg : old_gpas) {
                            if (!ok || cur_gpa_pg != old_gpa_pg) {
                                if (nstale < 16) stale[nstale++] = old_gpa_pg;
                                else { full = true; break; }
                            }
                        }
                        if (full) break;
                    }
                    _supervisor = prev_sup, _pf_fault = prev_pf;
                    if (full) _jit.invalidate_code();
                    else for (uint32_t k = 0; k < nstale; ++k) _jit.invalidate_page(stale[k] << JitState::kPageShift);
                };
                if (cr == 3) {
                    _tlb_cr3 = _g.cr3;
                    const bool pge = (_g.cr4 & kCr4Pge) != 0;
                    flush_tlb(pge);
                    _jit.switch_cr3();
                } else if (cr != 2) {
                    _tlb_cr0 = _g.cr0, _tlb_cr3 = _g.cr3, _tlb_cr4 = _g.cr4;
                    const bool mode_change = cr == 0 ? ((old_cr0 ^ _g.cr0) & (kCr0Pe | kCr0Pg)) != 0 : ((old_cr4 ^ _g.cr4) & (kCr4Pse | kCr4Pae)) != 0;
                    const bool tlb_change = cr == 0 ? ((old_cr0 ^ _g.cr0) & kCr0Wp) != 0 : ((old_cr4 ^ _g.cr4) & (kCr4Pge | kCr4Smep | kCr4Smap)) != 0;
                    if (mode_change) flush();
                    else if (tlb_change) {
                        flush_tlb();
                        if (cr == 4 && ((old_cr4 ^ _g.cr4) & (kCr4Pge | kCr4Smep))) {
                            recheck_code_vas();
                            if (!(_g.cr4 & kCr4Pge)) _jit.invalidate_verified();
                        }
                    }
                    if (cr == 0 && ((old_cr0 ^ _g.cr0) & kCr0Pe)) update_cpl();
                    set_shape();
                }
            }
            break;
        }
        case 0x21: case 0x23: { // MOV r32/r64, DRx / MOV DRx, r32/r64
            const bool dos_dpmi = _machine.firmware() && !_machine.firmware()->linux_user();
            if (!_machine.vm().software() && !dos_dpmi) return false;
            if (_machine.vm().software() && guest_tables() && (_g.cr0 & kCr0Pe) && ((_g.cs.attrib >> 5) & 3u) != 0)
                return raise_fault(kVecGp, true, 0);
            const uint32_t dr = in.reg & 7u, cb = _mode == 8 ? 8u : 4u;
            if (op == 0x21) set_reg(in.rm, cb, true, _dr[dr]);
            else _dr[dr] = reg(in.rm, cb, true);
            break;
        }
        case 0x30: case 0x32: { // WRMSR / RDMSR
            const bool dos_dpmi = _machine.firmware() && !_machine.firmware()->linux_user();
            if (!_machine.vm().software() && !dos_dpmi) return false;
            if (_machine.vm().software() && guest_tables() && (_g.cr0 & kCr0Pe) && ((_g.cs.attrib >> 5) & 3u) != 0)
                return raise_fault(kVecGp, true, 0);
            const uint32_t msr_idx = static_cast<uint32_t>(_g.rcx);
            if (!_machine.vm().software() && op == 0x30 && msr_idx == kMsrEfer) return false;
            uint64_t v = (_g.rdx << 32) | (_g.rax & 0xFFFFFFFFu);
            const uint64_t old_efer = _g.efer;
            if (!_cpu.msr_io(msr_idx, op == 0x32, v, _g))
                return _machine.vm().software() ? raise_fault(kVecGp, true, 0) : false;
            if (op == 0x32) set_reg(kAx, 4, true, v & 0xFFFFFFFFu), set_reg(kDx, 4, true, v >> 32);
            else if (_machine.vm().software() && msr_idx == kMsrEfer && ((old_efer ^ _g.efer) & (kEferLma | kEferNxe))) {
                _mode = (_g.efer & kEferLma) && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32) ? 4 : 2;
                _stack = _mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32) ? 4 : 2;
                _tlb_efer = _g.efer;
                flush();
                set_shape();
            } else if (_machine.vm().software() && msr_idx == kMsrEfer) {
                _tlb_efer = _g.efer;
            }
            break;
        }
        case 0x34: { // SYSENTER
            if (!_machine.vm().software() || !(_g.cr0 & kCr0Pe)) return raise_fault(kVecGp, true, 0);
            const uint16_t cs_base = static_cast<uint16_t>(_cpu.sysenter_cs() & 0xFFFCu);
            if (!cs_base) return raise_fault(kVecGp, true, 0);
            const bool lma = (_g.efer & kEferLma) != 0;
            const uint8_t new_mode = lma ? 8 : 4;
            const bool tlb_changed = (_mode == 8) != (new_mode == 8);
            const bool mode_changed = _mode != new_mode || _stack != new_mode;
            _g.rflags &= ~(kEflagsVm | kEflagsIf | kEflagsRf);
            _g.cs = {cs_base, static_cast<uint16_t>(lma ? kSegCode64 : kSegCode32), 0xFFFFFFFFu, 0};
            _g.ss = {static_cast<uint16_t>(cs_base + 8u), kSegData32, 0xFFFFFFFFu, 0};
            _g.rsp = lma ? _cpu.sysenter_esp() : (_cpu.sysenter_esp() & 0xFFFFFFFFu);
            _g.rip = lma ? _cpu.sysenter_eip() : (_cpu.sysenter_eip() & 0xFFFFFFFFu);
            _mode = new_mode, _stack = new_mode;
            if (tlb_changed) flush_tlb(false);
            const uint8_t prev_cpl = _cpl;
            update_cpl();
            if (mode_changed || _cpl != prev_cpl) set_shape();
            return true;
        }
        case 0x35: { // SYSEXIT
            if (!_machine.vm().software() || !(_g.cr0 & kCr0Pe) || ((_g.cs.attrib >> 5) & 3u) != 0) return raise_fault(kVecGp, true, 0);
            const uint16_t cs_base = static_cast<uint16_t>(_cpu.sysenter_cs() & 0xFFFCu);
            if (!cs_base) return raise_fault(kVecGp, true, 0);
            const bool ret64 = (_g.efer & kEferLma) && n == 8;
            if (ret64 && (!is_canonical(_g.rdx) || !is_canonical(_g.rcx))) return raise_fault(kVecGp, true, 0);
            const uint16_t cs_sel = static_cast<uint16_t>((ret64 ? cs_base + 32u : cs_base + 16u) | 3u);
            const uint16_t ss_sel = static_cast<uint16_t>((ret64 ? cs_base + 40u : cs_base + 24u) | 3u);
            const uint8_t new_mode = ret64 ? 8 : 4;
            const bool tlb_changed = (_mode == 8) != (new_mode == 8);
            const bool mode_changed = _mode != new_mode || _stack != new_mode;
            _g.cs = {cs_sel, static_cast<uint16_t>(ret64 ? 0x0AFBu : 0x0CFBu), 0xFFFFFFFFu, 0};
            _g.ss = {ss_sel, 0x0CF3u, 0xFFFFFFFFu, 0};
            _g.rip = ret64 ? _g.rdx : (_g.rdx & 0xFFFFFFFFu);
            _g.rsp = ret64 ? _g.rcx : (_g.rcx & 0xFFFFFFFFu);
            _mode = new_mode, _stack = new_mode;
            if (tlb_changed) flush_tlb(false);
            const uint8_t prev_cpl = _cpl;
            update_cpl();
            if (mode_changed || _cpl != prev_cpl) set_shape();
            return true;
        }
        case 0x31: {
            if ((_g.cr0 & kCr0Pe) && !_machine.firmware() && ((_g.cs.attrib >> 5) & 3u) != 0 && (_g.cr4 & (1ull << 2)))
                return raise_fault(kVecGp, true, 0); // CR4.TSD
            const uint64_t tsc = rdtsc();
            set_reg(kAx, 4, true, tsc & 0xFFFFFFFFu);
            set_reg(kDx, 4, true, tsc >> 32);
            break;
        }
        case 0xA2: // CPUID
            if (!_machine.vm().software()) return false;
            _cpu.cpuid_io(_g);
            break;
        case 0xB0: case 0xB1: { // CMPXCHG
            const Operand o = operand(in, n, true);
            const uint64_t dst = get(o, n, in.rex), acc = reg(kAx, n, in.rex);
            if (!_ok) return false;
            if (acc == dst) {
                put(o, n, in.rex, reg(in.reg, n, in.rex));
                if (!_ok) return false;
                alu.sub(acc, dst);
            } else {
                // Intel SDM: CMPXCHG always writes the memory operand (checks write permission even on mismatch).
                if (o.memory) {
                    put(o, n, in.rex, dst);
                    if (!_ok) return false;
                }
                alu.sub(acc, dst);
                set_reg(kAx, n, in.rex, dst);
            }
            break;
        }
        case 0xC0: case 0xC1: { // XADD
            const Operand o = operand(in, n, true);
            const uint64_t dst = get(o, n, in.rex), src = reg(in.reg, n, in.rex);
            if (!_ok) return false;
            const uint64_t sum = alu.add(dst, src);
            if (o.memory) {
                put(o, n, in.rex, sum);
                if (_ok) set_reg(in.reg, n, in.rex, dst);
            } else {
                set_reg(in.reg, n, in.rex, dst);
                put(o, n, in.rex, sum);
            }
            break;
        }
        case 0xC7: { // CMPXCHG8B / CMPXCHG16B
            if ((in.reg & 7u) != 1 || in.mod == 3) return false;
            if (n == 8) {
                const uint64_t va = linear(in.seg, offset(in), 16, true);
                if (!_ok) return false;
                if ((va & 15u) != 0) return raise_fault(kVecGp, true, 0);
                if (!(_machine.firmware() && _machine.firmware()->linux_user()) && !page(va, true)) return false;
                const uint64_t lo = load(va, 8), hi = load(va + 8u, 8);
                if (!_ok) return false;
                if (lo == _g.rax && hi == _g.rdx) {
                    store(va, 8, _g.rbx);
                    store(va + 8u, 8, _g.rcx);
                    alu.set(kEflagsZf, kEflagsZf);
                } else {
                    _g.rax = lo, _g.rdx = hi;
                    alu.set(kEflagsZf, 0);
                }
                break;
            }
            const uint64_t va = linear(in.seg, offset(in), 8, true);
            if (!_ok) return false;
            if (!(_machine.firmware() && _machine.firmware()->linux_user())) {
                const uint64_t end_va = _mode == 8 ? (va + 7u) : ((va + 7u) & 0xFFFFFFFFu);
                if (!page(va, true) || ((va & 0xFFFu) + 8u > 4096u && !page(end_va, true))) return false;
            }
            const uint64_t mem = load(va, 8);
            if (!_ok) return false;
            const uint64_t expected = (_g.rdx << 32) | (_g.rax & 0xFFFFFFFFu);
            if (mem == expected) {
                store(va, 8, (_g.rcx << 32) | (_g.rbx & 0xFFFFFFFFu));
                alu.set(kEflagsZf, kEflagsZf);
            } else {
                set_reg(kAx, 4, true, mem & 0xFFFFFFFFu);
                set_reg(kDx, 4, true, mem >> 32);
                alu.set(kEflagsZf, 0);
            }
            break;
        }
        case 0xB2: case 0xB4: case 0xB5: { // LSS / LFS / LGS
            if (in.mod == 3) return false;
            const uint64_t va = linear(in.seg, offset(in), n + 2u, false);
            const uint64_t off = load(va, n);
            const uint16_t sel = static_cast<uint16_t>(load(va + n, 2));
            const Seg s = op == 0xB2 ? kSs : op == 0xB4 ? kFs : kGs;
            if (!_ok || !load_seg(s, sel)) return false;
            set_reg(in.reg, n, in.rex, off);
            break;
        }
        case 0xA0: case 0xA8: push(n, op == 0xA0 ? _g.fs.selector : _g.gs.selector); break;
        case 0xA1: case 0xA9: {
            const uint16_t sel = static_cast<uint16_t>(pop(n));
            if (!_ok || !load_seg(op == 0xA1 ? kFs : kGs, sel)) return false;
            break;
        }
        case 0xA4: case 0xA5: case 0xAC: case 0xAD: {
            const Operand o = operand(in, n, true);
            uint32_t count = static_cast<uint32_t>(op & 1u ? _g.rcx : static_cast<uint64_t>(in.imm)) & (n == 8 ? 63u : 31u);
            const uint64_t v = get(o, n, in.rex);
            if (count && _ok) {
                const uint32_t bits = n * 8u;
                // Intel SDM: 16-bit SHLD/SHRD with count > 16 is architecturally undefined (wraps mod 16 on modern x86).
                if (count > bits) count %= bits;
                if (count) put(o, n, in.rex, alu.shift_double(op & 8u, v, reg(in.reg, n, in.rex), count));
            }
            break;
        }
        case 0xAF: {
            const uint64_t m = get(operand(in, n, false), n, in.rex);
            if (!_ok) return false;
            if (n == 8) {
#ifdef __SIZEOF_INT128__
                const __int128 r = static_cast<__int128>(static_cast<int64_t>(reg(in.reg, 8, in.rex))) * static_cast<__int128>(static_cast<int64_t>(m));
                set_reg(in.reg, 8, in.rex, static_cast<uint64_t>(r));
                alu.product(r != static_cast<__int128>(static_cast<int64_t>(r)));
                break;
#else
                return false;
#endif
            }
            const int64_t r = extend(reg(in.reg, n, in.rex), n) * extend(m, n);
            const bool more = r != extend(static_cast<uint64_t>(r), n);
            set_reg(in.reg, n, in.rex, static_cast<uint64_t>(r));
            alu.product(more);
            break;
        }
        case 0xB6: case 0xB7: case 0xBE: case 0xBF: {
            const uint32_t bytes = op & 1u ? 2 : 1;
            const uint64_t v = get(operand(in, bytes, false), bytes, in.rex);
            if (!_ok) return false;
            set_reg(in.reg, n, in.rex, op & 8u ? static_cast<uint64_t>(extend(v, bytes)) : v);
            break;
        }
        case 0xB8: { // POPCNT (F3)
            if (in.rep != 0xF3) return false;
            const uint64_t v = get(operand(in, n, false), n, in.rex);
            if (!_ok) return false;
            set_reg(in.reg, n, in.rex, static_cast<uint64_t>(__builtin_popcountll(v)));
            alu.set(Alu::kAll, v ? 0 : kEflagsZf);
            break;
        }
        case 0xBC: case 0xBD: {
            const uint64_t v = get(operand(in, n, false), n, in.rex);
            if (!_ok) return false;
            if (in.rep == 0xF3) { // TZCNT / LZCNT
                const uint32_t bits = n * 8u;
                const uint64_t res = v ? static_cast<uint64_t>(op == 0xBC ? __builtin_ctzll(v) : static_cast<int>(bits - 1u) - (63 - __builtin_clzll(v))) : bits;
                set_reg(in.reg, n, in.rex, res);
                alu.set(kEflagsCf | kEflagsZf, (v ? 0u : kEflagsCf) | (res ? 0u : kEflagsZf));
                break;
            }
            alu.set(kEflagsZf, v ? 0 : kEflagsZf);
            if (v) set_reg(in.reg, n, in.rex, static_cast<uint64_t>(op == 0xBC ? __builtin_ctzll(v) : 63 - __builtin_clzll(v)));
            break;
        }
        case 0xA3: case 0xAB: case 0xB3: case 0xBB: case 0xBA: {
            const uint32_t which = op == 0xBA ? in.reg & 7u : 4u | (op >> 3 & 3u);
            if (which < 4) return false;
            const uint32_t bits = n * 8u;
            uint32_t pos = 0;
            Operand o{};
            if (op == 0xBA) {
                pos = static_cast<uint32_t>(in.imm) & (bits - 1u);
                o = operand(in, n, which != 4);
            } else if (in.mod == 3) {
                pos = static_cast<uint32_t>(reg(in.reg, n, in.rex)) & (bits - 1u);
                o = {false, in.rm, 0};
            } else {
                const int64_t idx = extend(reg(in.reg, n, in.rex), n);
                const uint32_t shift = n == 2 ? 4u : n == 4 ? 5u : 6u;
                const int64_t elem = idx >> shift;
                pos = static_cast<uint32_t>(idx) & (bits - 1u);
                const uint64_t off = (offset(in) + static_cast<uint64_t>(elem * static_cast<int64_t>(n))) & low(in.address);
                o = {true, 0, linear(in.seg, off, n, which != 4)};
            }
            const uint64_t v = get(o, n, in.rex), bit = 1ull << pos;
            if (!_ok) return false;
            alu.set(kEflagsCf, v & bit ? kEflagsCf : 0);
            if (which != 4) put(o, n, in.rex, which == 5 ? v | bit : which == 6 ? v & ~bit : v ^ bit);
            break;
        }
        default: return false;
        }
    }
    if (_ok) _g.rip = next;
    return _ok;
}

bool Interpreter::step(const Insn& in) {
    if (in.op & kOp0F) return step_0f(in);
    const uint32_t op = in.op, n = in.size;
    const uint64_t next = _g.rip + in.len, imm = static_cast<uint64_t>(in.imm) & low(n);
    Alu alu{_g.rflags, n};
    if (op < 0x40 && (op & 7u) < 6) {
        const uint32_t which = op >> 3;
        const bool to_reg = op & 2u, keeps = which == 7;
        if (op & 4u) {
            const uint64_t r = alu.op(which, reg(kAx, n, true), imm);
            if (!keeps) set_reg(kAx, n, true, r);
        } else {
            const Operand o = operand(in, n, !to_reg && !keeps);
            const uint64_t m = get(o, n, in.rex), v = reg(in.reg, n, in.rex);
            if (!_ok) return false;
            const uint64_t r = to_reg ? alu.op(which, v, m) : alu.op(which, m, v);
            if (!keeps) to_reg ? set_reg(in.reg, n, in.rex, r) : put(o, n, in.rex, r);
        }
        _g.rip = next;
        return _ok;
    }
    if ((op & 0xF0u) == 0x70) {
        alu.condition(op) ? jump(next + static_cast<uint64_t>(in.imm), n) : jump(next, _mode);
        return _ok;
    }
    switch (op) {
    case 0x06: case 0x0E: case 0x16: case 0x1E: {
        const uint16_t selectors[] = {_g.es.selector, _g.cs.selector, _g.ss.selector, _g.ds.selector};
        push(n, selectors[op >> 3 & 3u]);
        break;
    }
    case 0x07: case 0x17: case 0x1F: {
        const uint16_t sel = static_cast<uint16_t>(pop(n));
        if (!_ok || !load_seg(static_cast<Seg>(op >> 3 & 3u), sel)) return false;
        break;
    }
    case 0x27: case 0x2F: {
        const uint8_t old_al = static_cast<uint8_t>(_g.rax);
        const bool old_cf = (_g.rflags & kEflagsCf) != 0, old_af = (_g.rflags & kEflagsAf) != 0, sub = op == 0x2F;
        uint8_t al = old_al;
        bool cf = false, af = false;
        if ((al & 0x0Fu) > 9 || old_af) {
            const int v = sub ? al - 6 : al + 6;
            al = static_cast<uint8_t>(v);
            cf = old_cf || (sub ? v < 0 : v > 0xFF);
            af = true;
        }
        if (old_al > 0x99 || old_cf) {
            al = static_cast<uint8_t>(sub ? al - 0x60 : al + 0x60);
            cf = true;
        }
        set_reg(kAx, 1, false, al);
        alu.set(kEflagsCf | kEflagsAf, (cf ? kEflagsCf : 0u) | (af ? kEflagsAf : 0u));
        Alu{_g.rflags, 1}.result(al);
        break;
    }
    case 0x37: case 0x3F: {
        uint8_t al = static_cast<uint8_t>(_g.rax), ah = static_cast<uint8_t>(_g.rax >> 8);
        const bool adj = (al & 0x0Fu) > 9 || (_g.rflags & kEflagsAf);
        if (adj) {
            al = static_cast<uint8_t>(op == 0x37 ? al + 6 : al - 6);
            ah = static_cast<uint8_t>(op == 0x37 ? ah + 1 : ah - 1);
        }
        al &= 0x0Fu;
        set_reg(kAx, 2, true, static_cast<uint16_t>(ah << 8 | al));
        alu.set(kEflagsCf | kEflagsAf, adj ? kEflagsCf | kEflagsAf : 0u);
        break;
    }
    case 0x40: case 0x41: case 0x42: case 0x43: case 0x44: case 0x45: case 0x46: case 0x47:
    case 0x48: case 0x49: case 0x4A: case 0x4B: case 0x4C: case 0x4D: case 0x4E: case 0x4F: set_reg(in.rm, n, true, alu.step(reg(in.rm, n, true), op & 8u)); break;
    case 0x50: case 0x51: case 0x52: case 0x53: case 0x54: case 0x55: case 0x56: case 0x57: push(n, reg(in.rm, n, true)); break;
    case 0x58: case 0x59: case 0x5A: case 0x5B: case 0x5C: case 0x5D: case 0x5E: case 0x5F: {
        const uint64_t v = pop(n);
        if (!_ok) return false;
        set_reg(in.rm, n, true, v);
        break;
    }
    case 0x60: {
        const uint64_t sp = _g.rsp;
        for (uint32_t i = 0; i < 8; ++i) push(n, i == kSp ? sp : gpr(i));
        break;
    }
    case 0x61: {
        const uint64_t sp0 = _g.rsp & low(_stack);
        uint64_t vals[8]{};
        for (uint32_t i = 0; i < 8; ++i) {
            vals[7u - i] = load(linear(kSs, (sp0 + i * n) & low(_stack), n, false), n);
            if (!_ok) return false;
        }
        for (uint32_t i = 0; i < 8; ++i)
            if (i != kSp) set_reg(i, n, true, vals[i]);
        set_reg(kSp, _stack, true, sp0 + 8u * n);
        break;
    }
    case 0x63: {
        if (_mode != 8) { // ARPL r/m16, r16 (valid only in protected mode)
            if (!(_g.cr0 & kCr0Pe) || (_g.rflags & kEflagsVm)) return raise_fault(6);
            const Operand o = operand(in, 2, true);
            const uint16_t dst = static_cast<uint16_t>(get(o, 2, in.rex));
            if (!_ok) return false;
            const uint16_t src = static_cast<uint16_t>(reg(in.reg, 2, in.rex));
            if ((dst & 3u) < (src & 3u)) {
                put(o, 2, in.rex, (dst & ~3u) | (src & 3u));
                if (!_ok) return false;
                _g.rflags |= kEflagsZf;
            } else {
                _g.rflags &= ~kEflagsZf;
            }
            break;
        }
        const uint32_t from = n == 2 ? 2u : 4u;
        const uint64_t v = get(operand(in, from, false), from, in.rex);
        if (!_ok) return false;
        set_reg(in.reg, n, in.rex, static_cast<uint64_t>(extend(v, from)));
        break;
    }
    case 0x68: case 0x6A: push(n, imm); break;
    case 0x69: case 0x6B: {
        const uint64_t m = get(operand(in, n, false), n, in.rex);
        if (!_ok) return false;
        if (n == 8) {
#ifdef __SIZEOF_INT128__
            const __int128 r = static_cast<__int128>(static_cast<int64_t>(m)) * static_cast<__int128>(in.imm);
            set_reg(in.reg, 8, in.rex, static_cast<uint64_t>(r));
            alu.product(r != static_cast<__int128>(static_cast<int64_t>(r)));
            break;
#else
            return false;
#endif
        }
        const int64_t r = extend(m, n) * in.imm;
        const bool more = r != extend(static_cast<uint64_t>(r), n);
        set_reg(in.reg, n, in.rex, static_cast<uint64_t>(r));
        alu.product(more);
        break;
    }
    case 0x80: case 0x81: case 0x83: {
        const uint32_t which = in.reg & 7u;
        const Operand o = operand(in, n, which != 7);
        const uint64_t v = get(o, n, in.rex);
        if (!_ok) return false;
        const uint64_t r = alu.op(which, v, imm);
        if (which != 7) put(o, n, in.rex, r);
        break;
    }
    case 0x84: case 0x85: {
        const uint64_t v = get(operand(in, n, false), n, in.rex);
        if (!_ok) return false;
        alu.logic(v & reg(in.reg, n, in.rex));
        break;
    }
    case 0x86: case 0x87: {
        const Operand o = operand(in, n, true);
        const uint64_t v = get(o, n, in.rex);
        put(o, n, in.rex, reg(in.reg, n, in.rex));
        set_reg(in.reg, n, in.rex, v);
        break;
    }
    case 0x88: case 0x89: put(operand(in, n, true), n, in.rex, reg(in.reg, n, in.rex)); break;
    case 0x8A: case 0x8B: {
        const uint64_t v = get(operand(in, n, false), n, in.rex);
        if (!_ok) return false;
        set_reg(in.reg, n, in.rex, v);
        break;
    }
    case 0x8C: {
        const uint16_t selectors[] = {_g.es.selector, _g.cs.selector, _g.ss.selector, _g.ds.selector, _g.fs.selector, _g.gs.selector};
        if ((in.reg & 7u) > kGs) return false;
        const uint32_t bytes = in.mod == 3 ? n : 2;
        put(operand(in, bytes, true), bytes, in.rex, selectors[in.reg & 7u]);
        break;
    }
    case 0x8D:
        if (in.mod == 3) return false;
        set_reg(in.reg, n, in.rex, offset(in));
        break;
    case 0x8E: {
        const uint32_t s = in.reg & 7u;
        if (s == kCs || s > kGs) return false;
        const uint32_t bytes = in.mod == 3 ? n : 2;
        const uint16_t sel = static_cast<uint16_t>(get(operand(in, bytes, false), bytes, in.rex));
        if (!_ok || !load_seg(static_cast<Seg>(s), sel)) return false;
        break;
    }
    case 0x8F: {
        if (in.reg & 7u) return false;
        const uint64_t v = pop(n);
        put(operand(in, n, true), n, in.rex, v);
        break;
    }
    case 0x90: case 0x91: case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x97: {
        if (in.rm == kAx) break;
        const uint64_t v = reg(in.rm, n, true);
        set_reg(in.rm, n, true, reg(kAx, n, true)), set_reg(kAx, n, true, v);
        break;
    }
    case 0x98: set_reg(kAx, n, true, static_cast<uint64_t>(extend(reg(kAx, n / 2u, true), n / 2u))); break;
    case 0x99: set_reg(kDx, n, true, alu.top(reg(kAx, n, true)) ? ~0ull : 0); break;
    case 0x9B:
        if (((_g.cr0 & (kCr0Ts | 2u)) == (kCr0Ts | 2u)) && !_machine.firmware()) return raise_fault(7); // CR0.TS && CR0.MP -> #NM
        return step_x87(in);
    case 0xD8: case 0xD9: case 0xDA: case 0xDB: case 0xDC: case 0xDD: case 0xDE: case 0xDF:
        if ((_g.cr0 & (kCr0Ts | 4u)) && !_machine.firmware()) return raise_fault(7); // CR0.TS || CR0.EM -> #NM
        return step_x87(in);
    case 0x9A: case 0xEA: {
        if ((_g.cr0 & kCr0Pe) && !_machine.vm().software()) return false;
        const uint64_t to_ip = static_cast<uint64_t>(in.disp) & low(n);
        const uint16_t to_cs = static_cast<uint16_t>(in.imm);
        return far_transfer(to_cs, to_ip, n, next, op == 0x9A);
    }
    case 0x9E: {
        constexpr uint64_t kSahf = kEflagsSf | kEflagsZf | kEflagsAf | kEflagsPf | kEflagsCf;
        _g.rflags = (_g.rflags & ~kSahf) | ((_g.rax >> 8) & kSahf);
        break;
    }
    case 0x9F: set_reg(kAx + 4u, 1, false, (_g.rflags & 0xD5u) | 2u); break;
    case 0x9C:
        if ((_g.rflags & kEflagsVm) && !ports_allowed()) return raise_fault(kVecGp, true, 0);
        push(n, _g.rflags & ~kEflagsVm);
        break;
    case 0x9D: {
        if ((_g.rflags & kEflagsVm) && !ports_allowed()) return raise_fault(kVecGp, true, 0);
        const uint32_t cpl = (_g.cr0 & kCr0Pe) ? ((_g.ss.attrib >> 5) & 3u) : 0u;
        const uint32_t iopl = static_cast<uint32_t>((_g.rflags >> 12) & 3u);
        const bool ring0 = cpl == 0;
        const bool can_if = !(_g.cr0 & kCr0Pe) || (_machine.vm().software() && !guest_tables()) || cpl <= iopl;
        uint64_t may = Alu::kAll | kEflagsTf | (can_if ? kEflagsIf : 0u) | kEflagsDf | kEflagsNt | 0x240000u | (ring0 ? kEflagsIopl : 0u);
        if (n == 2) may &= 0xFFFFu;
        const uint64_t v = pop(n);
        if (!_ok) return false;
        _g.rflags = (_g.rflags & ~may) | (v & may);
        if (can_if && (v & kEflagsIf) && (!_machine.vm().software() || _machine.irq_pending() || _cpu.lapic().pending() >= 0)) _last = true;
        break;
    }
    case 0xA0: case 0xA1: case 0xA2: case 0xA3: {
        const uint64_t at = linear(in.seg, static_cast<uint64_t>(in.disp) & low(in.address), n, op & 2u);
        if (op & 2u) store(at, n, reg(kAx, n, true));
        else set_reg(kAx, n, true, load(at, n));
        break;
    }
    case 0xA4: case 0xA5: case 0xA6: case 0xA7: case 0xAA: case 0xAB: case 0xAC: case 0xAD: case 0xAE: case 0xAF: return string(in);
    case 0x6C: case 0x6D: case 0x6E: case 0x6F: return string_io(in);
    case 0xA8: case 0xA9: alu.logic(reg(kAx, n, true) & imm); break;
    case 0xB0: case 0xB1: case 0xB2: case 0xB3: case 0xB4: case 0xB5: case 0xB6: case 0xB7:
    case 0xB8: case 0xB9: case 0xBA: case 0xBB: case 0xBC: case 0xBD: case 0xBE: case 0xBF: set_reg(in.rm, n, in.rex, imm); break;
    case 0xC0: case 0xC1: case 0xD0: case 0xD1: case 0xD2: case 0xD3: {
        const Operand o = operand(in, n, true);
        const uint64_t v = get(o, n, in.rex);
        if (!_ok) return false;
        put(o, n, in.rex, alu.shift(in.reg & 7u, v, op < 0xD0 ? static_cast<uint32_t>(imm) & 0xFFu : op < 0xD2 ? 1u : static_cast<uint32_t>(_g.rcx & 0xFFu)));
        break;
    }
    case 0xC2: case 0xC3: {
        const uint64_t sp = _g.rsp & low(_stack);
        const uint64_t to = load(linear(kSs, sp, n, false), n) & low(n);
        if (!_ok) return false;
        if (_mode == 8) {
            if (!_linux_user && !is_canonical(to)) return raise_fault(kVecGp, true, 0);
        } else if (to > _g.cs.limit) {
            if ((_g.cr0 & kCr0Pe) && !(_g.rflags & kEflagsVm)) return raise_fault(kVecGp, true, 0);
            return false;
        }
        set_reg(kSp, _stack, true, sp + n + (op == 0xC2 ? (static_cast<uint64_t>(in.imm) & 0xFFFFu) : 0u));
        _g.rip = to;
        return true;
    }
    case 0xC4: case 0xC5: {
        if (in.mod == 3 || ((_g.cr0 & kCr0Pe) && !_machine.vm().software())) return false;
        const uint64_t va = linear(in.seg, offset(in), n + 2u, false);
        const uint64_t off = load(va, n);
        const uint16_t sel = static_cast<uint16_t>(load(va + n, 2));
        if (!_ok || !load_seg(op == 0xC4 ? kEs : kDs, sel)) return false;
        set_reg(in.reg, n, in.rex, off);
        break;
    }
    case 0xC6: case 0xC7:
        if (in.reg & 7u) return false;
        put(operand(in, n, true), n, in.rex, imm);
        break;
    case 0xC8: {
        const uint32_t frame = static_cast<uint32_t>(in.disp) & 0xFFFFu, level = static_cast<uint32_t>(in.imm) & 31u;
        push(n, reg(kBp, n, true));
        const uint64_t frame_temp = _g.rsp & low(_stack);
        if (level > 0) {
            for (uint32_t i = 1; i < level; ++i) {
                set_reg(kBp, _stack, true, _g.rbp - n);
                push(n, load(linear(kSs, _g.rbp & low(_stack), n, false), n));
            }
            push(n, frame_temp);
        }
        set_reg(kBp, n, true, frame_temp);
        set_reg(kSp, _stack, true, frame_temp - frame);
        break;
    }
    case 0xC9:
        set_reg(kSp, _stack, true, _g.rbp);
        set_reg(kBp, n, true, pop(n));
        break;
    case 0xCA: case 0xCB: {
        if ((_g.cr0 & kCr0Pe) && !_machine.vm().software()) return false;
        const uint32_t old_cpl = (_g.cr0 & kCr0Pe) ? ((_g.cs.attrib >> 5) & 3u) : 0u;
        const uint64_t to_ip = pop(n) & low(n);
        const uint16_t to_cs = static_cast<uint16_t>(pop(n));
        if (!_ok) return false;
        abi::x86::VmSeg cs_desc{};
        uint32_t new_cpl = old_cpl;
        if (!check_far_target(to_cs, to_ip, true, cs_desc, new_cpl)) return false;
        const uint64_t imm_add = op == 0xCA ? (static_cast<uint64_t>(in.imm) & 0xFFFFu) : 0u;
        if (imm_add) set_reg(kSp, _stack, true, _g.rsp + imm_add);
        if ((_g.cr0 & kCr0Pe) && guest_tables() && new_cpl > old_cpl) {
            const uint64_t new_sp = pop(n);
            const uint16_t new_ss = static_cast<uint16_t>(pop(n));
            if (!_ok) return false;
            const bool lma = (_g.efer & kEferLma) != 0;
            const uint32_t ss_err = new_ss & 0xFFFCu;
            abi::x86::VmSeg ss_desc{};
            if (ss_err == 0) {
                if (!lma || new_cpl == 3 || (new_ss & 3u) != new_cpl) return raise_fault(kVecGp, true, 0);
                ss_desc = {new_ss, static_cast<uint16_t>(new_cpl << 5), 0xFFFFFFFFu, 0};
            } else {
                bool ss_np = false;
                if (!read_desc(new_ss, ss_desc, false, &ss_np) && !ss_np) return raise_fault(kVecGp, true, ss_err);
                if ((ss_desc.attrib & 0x1Au) != 0x12u || (new_ss & 3u) != new_cpl || ((ss_desc.attrib >> 5) & 3u) != new_cpl)
                    return raise_fault(kVecGp, true, ss_err);
                if (ss_np) return raise_fault(12u, true, ss_err);
                ss_desc.selector = static_cast<uint16_t>((new_ss & ~3u) | new_cpl);
            }
            const uint8_t old_mode = _mode;
            _g.cs = cs_desc;
            _g.ss = ss_desc;
            _mode = lma && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32) ? 4 : 2;
            _stack = _mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32) ? 4 : 2;
            if ((old_mode == 8) != (_mode == 8)) flush_tlb(false);
            _g.rsp = (new_sp + imm_add) & low(_stack);
            clear_priv_data_segs(new_cpl);
            update_cpl();
            set_shape();
            _g.rip = to_ip;
            return true;
        }
        if (!load_seg(kCs, cs_desc.selector)) return false;
        _g.rip = to_ip;
        return true;
    }
    case 0xCC: case 0xCD: {
        if (!_machine.vm().software()) return false;
        const uint32_t vec = op == 0xCC ? 3u : static_cast<uint32_t>(in.imm & 0xFFu);
        if (_g.cr0 & kCr0Pe) {
            if (_machine.firmware() && _machine.firmware()->linux_user()) {
                if (vec == 3u) {
                    _g.rip = next;
                    return raise_fault(3u);
                }
                if (vec != 0x80) return false;
                _g.rip = next;
                const abi::x86::VmSeg prev_segs[6] = {_g.es, _g.cs, _g.ss, _g.ds, _g.fs, _g.gs};
                const bool ok = _machine.firmware()->user_syscall(_machine, _g, false);
                if (ok) {
                    const uint8_t new_mode = (_g.efer & kEferLma) && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32 ? 4 : 2);
                    const uint8_t new_stack = new_mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32 ? 4 : 2);
                    const abi::x86::VmSeg cur_segs[6] = {_g.es, _g.cs, _g.ss, _g.ds, _g.fs, _g.gs};
                    bool segs_changed = (new_mode != _mode || new_stack != _stack);
                    for (uint32_t i = 0; !segs_changed && i < 6; ++i) {
                        if (cur_segs[i].base != prev_segs[i].base || cur_segs[i].limit != prev_segs[i].limit ||
                            cur_segs[i].attrib != prev_segs[i].attrib)
                            segs_changed = true;
                    }
                    if (segs_changed) {
                        _mode = new_mode;
                        _stack = new_stack;
                        set_shape();
                        _region_changed = true;
                    }
                }
                if (_machine.stopped()) _last = true;
                return ok;
            }
            if (_machine.firmware() && _machine.firmware()->protected_mode()) return false; // DPMI intercepts protected-mode INT n
            return deliver_pm(vec, false, 0, next, true);
        }
        const uint16_t to_ip = static_cast<uint16_t>(load(vec * 4u, 2));
        const uint16_t to_cs = static_cast<uint16_t>(load(vec * 4u + 2u, 2));
        push(2, _g.rflags & 0xFFFFu);
        push(2, _g.cs.selector);
        push(2, next & 0xFFFFu);
        if (!_ok || !load_seg(kCs, to_cs)) return false;
        _g.rflags &= ~(kEflagsIf | kEflagsTf);
        _g.rip = to_ip;
        _last = true;
        return true;
    }
    case 0xCF: {
        if (!_machine.vm().software()) return false;
        const uint32_t old_cpl = (_g.cr0 & kCr0Pe) ? ((_g.cs.attrib >> 5) & 3u) : 0u;
        const uint32_t old_iopl = static_cast<uint32_t>((_g.rflags >> 12) & 3u);
        const uint64_t to_ip = pop(n) & low(n);
        const uint16_t to_cs = static_cast<uint16_t>(pop(n));
        const uint64_t f = pop(n);
        if (!_ok) return false;
        abi::x86::VmSeg cs_desc{};
        uint32_t new_cpl = old_cpl;
        if (!check_far_target(to_cs, to_ip, true, cs_desc, new_cpl)) return false;
        uint64_t new_sp = 0;
        uint16_t new_ss = 0;
        const bool lm = (_g.efer & kEferLma) && _mode == 8;
        const bool outer = lm || ((_g.cr0 & kCr0Pe) && guest_tables() && new_cpl > old_cpl);
        abi::x86::VmSeg ss_desc{};
        if (outer) {
            new_sp = pop(n);
            new_ss = static_cast<uint16_t>(pop(n));
            if (!_ok) return false;
            const uint32_t ss_err = new_ss & 0xFFFCu;
            if (ss_err == 0) {
                if (!lm || !(cs_desc.attrib & kSegLong) || new_cpl == 3 || (new_ss & 3u) != new_cpl) return raise_fault(kVecGp, true, 0);
                ss_desc = {new_ss, static_cast<uint16_t>(new_cpl << 5), 0xFFFFFFFFu, 0};
            } else {
                bool ss_np = false;
                if (!read_desc(new_ss, ss_desc, false, &ss_np) && !ss_np) return raise_fault(kVecGp, true, ss_err);
                if ((ss_desc.attrib & 0x1Au) != 0x12u || (new_ss & 3u) != new_cpl || ((ss_desc.attrib >> 5) & 3u) != new_cpl)
                    return raise_fault(kVecGp, true, ss_err);
                if (ss_np) return raise_fault(12u, true, ss_err);
                ss_desc.selector = static_cast<uint16_t>((new_ss & ~3u) | new_cpl);
            }
        }
        const bool lma = (_g.efer & kEferLma) != 0;
        const uint8_t old_mode = _mode;
        if (!(_g.cr0 & kCr0Pe)) {
            if (!load_seg(kCs, to_cs)) return false;
        } else {
            _g.cs = cs_desc;
            _mode = lma && (_g.cs.attrib & kSegLong) ? 8 : (_g.cs.attrib & kSegDefault32) ? 4 : 2;
            if (outer) {
                _g.ss = ss_desc;
                _stack = _mode == 8 ? 8 : (_g.ss.attrib & kSegDefault32) ? 4 : 2;
                _g.rsp = new_sp & low(_stack);
                if (new_cpl > old_cpl) clear_priv_data_segs(new_cpl);
                update_cpl();
            } else if (_mode == 8) {
                _stack = 8;
            }
            if ((old_mode == 8) != (_mode == 8)) flush_tlb(false);
            set_shape();
        }
        const uint64_t old_flags = _g.rflags;
        const bool can_if = !(_g.cr0 & kCr0Pe) || (_machine.vm().software() && !guest_tables()) || old_cpl <= old_iopl;
        uint64_t mask = Alu::kAll | kEflagsTf | kEflagsDf | kEflagsNt | 0x250000u | (can_if ? kEflagsIf : 0u) | (old_cpl == 0 ? kEflagsIopl : 0u);
        if (n == 2) mask &= 0xFFFFu;
        _g.rflags = ((_g.rflags & ~mask) | (f & mask) | kEflagsFixed) & ~kEflagsVm;
        _g.rip = to_ip;
        if (!_machine.vm().software()) _last = true;
        else if (!(old_flags & kEflagsIf) && (_g.rflags & kEflagsIf) && (_machine.irq_pending() || _cpu.lapic().pending() >= 0)) _last = true;
        return true;
    }
    case 0xD4: {
        const uint8_t base = static_cast<uint8_t>(in.imm);
        if (!base) return raise_fault(0);
        const uint8_t al = static_cast<uint8_t>(_g.rax);
        set_reg(kAx, 2, true, static_cast<uint16_t>((al / base) << 8 | (al % base)));
        Alu{_g.rflags, 1}.result(al % base);
        break;
    }
    case 0xD5: {
        const uint8_t base = static_cast<uint8_t>(in.imm);
        const uint8_t al = static_cast<uint8_t>(((_g.rax >> 8) & 0xFFu) * base + (_g.rax & 0xFFu));
        set_reg(kAx, 2, true, al);
        Alu{_g.rflags, 1}.result(al);
        break;
    }
    case 0xD7: {
        const uint64_t at = ((_g.rbx & low(in.address)) + (_g.rax & 0xFFu)) & low(in.address);
        set_reg(kAx, 1, false, load(linear(in.seg, at, 1, false), 1));
        break;
    }
    case 0xE0: case 0xE1: case 0xE2: case 0xE3: {
        const uint64_t count = (_g.rcx - (op != 0xE3)) & low(in.address);
        if (op != 0xE3) set_reg(kCx, in.address, true, count);
        const bool z = _g.rflags & kEflagsZf;
        const bool taken = op == 0xE3 ? count == 0 : count != 0 && (op == 0xE2 || z == (op == 0xE1));
        taken ? jump(next + static_cast<uint64_t>(in.imm), n) : jump(next, _mode);
        return _ok;
    }
    case 0xE4: case 0xE5: case 0xE6: case 0xE7:
        if (!port(in, static_cast<uint16_t>(in.imm & 0xFF), !(op & 2u))) return false;
        break;
    case 0xEC: case 0xED: case 0xEE: case 0xEF:
        if (!port(in, static_cast<uint16_t>(_g.rdx), !(op & 2u))) return false;
        break;
    case 0xE8: {
        const uint64_t target = (next + static_cast<uint64_t>(in.imm)) & low(n);
        if (_mode == 8) {
            if (!_linux_user && !is_canonical(target)) return raise_fault(kVecGp, true, 0);
        } else if (target > _g.cs.limit) {
            if ((_g.cr0 & kCr0Pe) && !(_g.rflags & kEflagsVm)) return raise_fault(kVecGp, true, 0);
            return false;
        }
        push(n, next);
        if (!_ok) return false;
        _g.rip = target;
        return true;
    }
    case 0xE9: case 0xEB: jump(next + static_cast<uint64_t>(in.imm), n); return _ok;
    case 0xF4: // HLT: privileged in protected mode
        if (_machine.vm().software() && (_g.cr0 & kCr0Pe) && guest_tables() && ((_g.cs.attrib >> 5) & 3u) != 0)
            return raise_fault(kVecGp, true, 0);
        return false;
    case 0xF5: _g.rflags ^= kEflagsCf; break;
    case 0xF6: case 0xF7:
        if (!multiply(in, operand(in, n, (in.reg & 6u) == 2))) return false;
        break;
    case 0xF8: _g.rflags &= ~kEflagsCf; break;
    case 0xF9: _g.rflags |= kEflagsCf; break;
    case 0xFA: case 0xFB:
        if (!ports_allowed()) return raise_fault(kVecGp, true, 0); // needs the same rights
        if (op == 0xFB && (!_machine.vm().software() ||
                           ((_g.rflags & kEflagsIf) && (_machine.irq_pending() || _cpu.lapic().pending() >= 0))))
            _last = true;
        _g.rflags = op == 0xFA ? _g.rflags & ~kEflagsIf : _g.rflags | kEflagsIf;
        break;
    case 0xFC: _g.rflags &= ~kEflagsDf; break;
    case 0xFD: _g.rflags |= kEflagsDf; break;
    case 0xFE: case 0xFF: {
        const uint32_t which = in.reg & 7u;
        if (which == 7 || (op == 0xFE && which > 1)) return false;
        if (which == 3 || which == 5) {
            if (((_g.cr0 & kCr0Pe) && !_machine.vm().software()) || in.mod == 3) return false;
            const uint64_t va = linear(in.seg, offset(in), n + 2u, false);
            const uint64_t to_ip = load(va, n) & low(n);
            const uint16_t to_cs = static_cast<uint16_t>(load(va + n, 2));
            if (!_ok) return false;
            return far_transfer(to_cs, to_ip, n, next, which == 3);
        }
        const Operand o = operand(in, n, which < 2);
        const uint64_t v = get(o, n, in.rex);
        if (!_ok) return false;
        if (which < 2) {
            put(o, n, in.rex, alu.step(v, which == 1));
            break;
        }
        if (which == 6) {
            push(n, v);
            break;
        }
        if (which == 2) {
            const uint64_t target = v & low(n);
            if (_mode == 8) {
                if (!_linux_user && !is_canonical(target)) return raise_fault(kVecGp, true, 0);
            } else if (target > _g.cs.limit) {
                if ((_g.cr0 & kCr0Pe) && !(_g.rflags & kEflagsVm)) return raise_fault(kVecGp, true, 0);
                return false;
            }
            push(n, next);
            if (!_ok) return false;
            _g.rip = target;
            return true;
        }
        jump(v, n);
        return _ok;
    }
    default: return false;
    }
    if (_ok) _g.rip = next;
    return _ok;
}

static bool no_save_insn(const Insn& in, bool flat_cs) {
    const uint32_t op = in.op;
    if (op & kOp0F) {
        if ((op & ~0xFFu) != kOp0F) return false;
        const uint32_t o2 = op & 0xFFu;
        if (o2 == 0xB6 || o2 == 0xB7 || o2 == 0xBE || o2 == 0xBF || o2 == 0xAF || o2 == 0xBC || o2 == 0xBD) return true;
        if ((o2 & 0xF8u) == 0xC8) return true; // BSWAP
        if (o2 == 0xB8 && in.rep == 0xF3) return true; // POPCNT
        if ((o2 & 0xF0u) == 0x80) return flat_cs;
        if (in.mod != 3) return false;
        return (o2 & 0xF0u) == 0x40 || (o2 & 0xF0u) == 0x90 ||
               o2 == 0xA3 || o2 == 0xAB || o2 == 0xB3 || o2 == 0xBB || o2 == 0xBA ||
               o2 == 0xA4 || o2 == 0xAC || o2 == 0xA5 || o2 == 0xAD ||
               o2 == 0xB0 || o2 == 0xB1 || o2 == 0xC0 || o2 == 0xC1;
    }
    if (op < 0x40 && (op & 7u) < 6) return (op & 4u) || (op & 2u) || (op >> 3) == 7 || in.mod == 3;
    if ((op >= 0x40 && op <= 0x5F) || op == 0x63 || op == 0x68 || op == 0x6A || (op >= 0x90 && op <= 0x99) || (op >= 0xA8 && op <= 0xBF)) return true;
    if ((op & 0xF0u) == 0x70 || op == 0xE8 || op == 0xE9 || op == 0xEB || op == 0xC3) return flat_cs;
    if (op == 0x84 || op == 0x85 || (op >= 0x88 && op <= 0x8B)) return true;
    if (op == 0x8D) return in.mod != 3;
    if ((op == 0x80 || op == 0x81 || op == 0x83) && (in.reg & 7u) == 7) return true;
    if ((op == 0xC6 || op == 0xC7) && (in.reg & 7u) == 0) return true;
    if (op == 0xF5 || op == 0xF8 || op == 0xF9 || op == 0xFC || op == 0xFD) return true;
    if (in.mod != 3) return false;
    return op == 0x69 || op == 0x6B || op == 0x80 || op == 0x81 || op == 0x83 || op == 0x86 || op == 0x87 ||
           ((op == 0xF6 || op == 0xF7) && (in.reg & 7u) <= 5) ||
           ((op == 0xFE || op == 0xFF) && (in.reg & 7u) < 2) ||
           ((op == 0xC0 || op == 0xC1 || op == 0xD0 || op == 0xD1 || op == 0xD2 || op == 0xD3) && (in.reg & 7u) != 6);
}

bool Interpreter::attempt(const Insn& in) {
    if (no_save_insn(in, _mode == 8 || (_mode == 4 && _g.cs.limit == 0xFFFFFFFFu))) {
        if (step(in) && _ok) return true;
        _ok = true;
        return false;
    }
    struct Saved {
        uint64_t gprs[16], rip, rflags;
    } saved;
    static_assert(offsetof(abi::x86::VmRegs, rflags) == offsetof(Saved, rflags) && offsetof(abi::x86::VmRegs, rip) == offsetof(Saved, rip));
    memcpy(&saved, &_g, sizeof(saved));
    if (step(in) && _ok) return true;
    memcpy(&_g, &saved, sizeof(saved));
    _ok = true;
    return false;
}

// Probe permissions at the first legal offset. Expand-down data segments exclude the limit.
JitState::Segment Interpreter::jit_segment(Seg seg, const abi::x86::VmSeg& desc) {
    const bool down = (_g.cr0 & kCr0Pe) && !(_g.rflags & kEflagsVm) && (desc.attrib & 0xcu) == 4u;
    const uint64_t first = down ? uint64_t{desc.limit} + 1u : 0;
    const uint64_t last = down ? ((desc.attrib & kSegDefault32) ? 0xffffffffu : 0xffffu) : desc.limit;
    auto end = [&](bool write) {
        if (first + 3 > last) return 0u;
        linear(seg, first, 1, write);
        const bool ok = _ok;
        _ok = true, _fault = false;
        return ok ? static_cast<uint32_t>(last - first - 2) : 0u;
    };
    return {static_cast<uint32_t>(desc.base), end(false), end(true), static_cast<uint32_t>(first)};
}

void Interpreter::set_shape() {
    static_assert(offsetof(abi::x86::VmRegs, gs) == offsetof(abi::x86::VmRegs, cs) + 5u * sizeof(abi::x86::VmSeg));
    const bool is_linux_user = _machine.firmware() && _machine.firmware()->linux_user();
    const uint64_t cr0_bits = _g.cr0 & (kCr0Pe | kCr0Pg | kCr0Ts);
    const uint64_t rflags_vm = _g.rflags & kEflagsVm;
    const uint64_t efer_lma = _g.efer & kEferLma;
    const uint32_t map_gen = _machine.vm().map_generation();
    const uint8_t vga_planes = (_machine.cpus() == 1 && _machine.vga().is_planes_view()) ? 1u : 0u;
    uint8_t* const user_base = is_linux_user ? _machine.firmware()->user_host_base() : nullptr;
    const uint64_t user_size = is_linux_user ? _machine.firmware()->user_arena_size() : 0u;
    if (_shape_cache.valid &&
        _shape_cache.linux_user == is_linux_user &&
        _shape_cache.mode == _mode &&
        _shape_cache.stack == _stack &&
        _shape_cache.cpl == _cpl &&
        _shape_cache.vga_planes == vga_planes &&
        _shape_cache.map_gen == map_gen &&
        _shape_cache.cr0_bits == cr0_bits &&
        _shape_cache.rflags_vm == rflags_vm &&
        _shape_cache.efer_lma == efer_lma &&
        _shape_cache.user_base == user_base &&
        _shape_cache.user_size == user_size &&
        memcmp(_shape_cache.segs, &_g.cs, sizeof(_shape_cache.segs)) == 0) {
        // Translated real-mode segment loads update the live bases without
        // changing the cache key. Hardware may restore the original selectors
        // before the next exit, so a cache hit must restore their bases too.
        if (_shape.direct & 64u) {
            _state.segments[kEs].base = static_cast<uint32_t>(_g.es.base);
            _state.segments[kDs].base = static_cast<uint32_t>(_g.ds.base);
            _state.segments[kFs].base = static_cast<uint32_t>(_g.fs.base);
            _state.segments[kGs].base = static_cast<uint32_t>(_g.gs.base);
        }
        _state.dispatch_tag = _jit.dispatch_tag_for(
            ((is_linux_user && _g.cs.base == 0) || _mode == 8) ? 0u : static_cast<uint32_t>(_g.cs.base),
            ((is_linux_user && _g.cs.base == 0) || _mode == 8) ? 0xFFFFFFFFu : _g.cs.limit,
            _shape);
        return;
    }
    auto save_cache = [&]() {
        _shape_cache.valid = true;
        _shape_cache.linux_user = is_linux_user;
        _shape_cache.mode = _mode;
        _shape_cache.stack = _stack;
        _shape_cache.cpl = _cpl;
        _shape_cache.vga_planes = vga_planes;
        _shape_cache.map_gen = map_gen;
        _shape_cache.cr0_bits = cr0_bits;
        _shape_cache.rflags_vm = rflags_vm;
        _shape_cache.efer_lma = efer_lma;
        _shape_cache.user_base = user_base;
        _shape_cache.user_size = user_size;
        memcpy(_shape_cache.segs, &_g.cs, sizeof(_shape_cache.segs));
    };
    _shape.flat = 0;
    if (is_linux_user) {
        const bool arena_ok = user_base && user_size >= 4096u;
        _state.direct_ram = user_base;
        _state.arena_size = static_cast<uintptr_t>(user_size);
        _state.direct_end = 0;
        _state.high_end = 0;
        _state.code_map = nullptr;
        _state.page_map = arena_ok ? _jit.page_map(user_size) : nullptr;
        _state.vga_direct = nullptr;
        if (_mode == 8) {
            JitShape shape{8, 8, 0x0Fu, static_cast<uint8_t>(8u | (arena_ok ? (16u | 32u) : 0u) | (_cpl ? 128u : 0u))};
            _state.dispatch = _jit.dispatch_table();
            _state.dispatch_tag = _jit.dispatch_tag_for(0, 0xFFFFFFFFu, shape);
            _shape = shape;
            save_cache();
            return;
        }
        JitShape shape{_mode, _stack, 0, static_cast<uint8_t>(8u | (arena_ok ? 16u : 0u) | (_cpl ? 128u : 0u))};
        const abi::x86::VmSeg* const segments[] = {&_g.es, &_g.cs, &_g.ss, &_g.ds, &_g.fs, &_g.gs};
        for (uint32_t i = 0; i < 6; ++i) {
            JitState::Segment& s = _state.segments[i];
            s = {static_cast<uint32_t>(segments[i]->base), 0xFFFFFFFFu, 0xFFFFFFFFu};
            if (s.base == 0) shape.flat = static_cast<uint8_t>(shape.flat | (1u << i));
        }
        _state.dispatch = _jit.dispatch_table();
        const uint32_t cs_base = static_cast<uint32_t>(_g.cs.base);
        const uint32_t cs_limit = cs_base == 0u ? 0xFFFFFFFFu : _g.cs.limit;
        _state.dispatch_tag = _jit.dispatch_tag_for(cs_base, cs_limit, shape);
        _shape = shape;
        save_cache();
        return;
    }
    if (_mode == 8) {
        _state.direct_ram = nullptr;
        _state.direct_end = 0;
        _state.high_end = 0;
        _state.code_map = nullptr;
        _state.page_map = nullptr;
        _state.vga_direct = nullptr;
        JitShape shape{8, 8, 0x0Fu, static_cast<uint8_t>(_cpl ? 128u : 0u)};
        if (_machine.vm().software() && !(_g.cr0 & kCr0Ts)) shape.direct |= 8u;
        _state.dispatch = _jit.dispatch_table();
        _state.dispatch_tag = _jit.dispatch_tag_for(0u, 0xFFFFFFFFu, shape);
        _shape = shape;
        save_cache();
        return;
    }
    JitShape shape{_mode, _stack, 0, static_cast<uint8_t>(_cpl ? 128u : 0u)};
    const abi::x86::VmSeg* const segments[] = {&_g.es, &_g.cs, &_g.ss, &_g.ds, &_g.fs, &_g.gs};
    const bool real = !(_g.cr0 & kCr0Pe);
    bool real64k = real;
    for (uint32_t i = 0; i < 6; ++i) {
        const uint64_t limit = segments[i]->limit;
        if (limit != 0xFFFFu) real64k = false;
        JitState::Segment& s = _state.segments[i];
        if (real && limit == 0xFFFFu) {
            s = {static_cast<uint32_t>(segments[i]->base), 0xFFFDu, 0xFFFDu};
            continue;
        }
        s = jit_segment(static_cast<Seg>(i), *segments[i]);
        if (s.base == 0 && limit == 0xFFFFFFFFu && s.load_end && (i == kCs || s.store_end)) shape.flat = static_cast<uint8_t>(shape.flat | 1u << i);
    }
    if (real64k) shape.direct |= 64u;
    _state.direct_ram = nullptr;
    _state.direct_end = 0;
    _state.high_end = 0;
    _state.code_map = nullptr;
    _state.page_map = nullptr;
    _state.vga_direct = nullptr;
    if (!(_g.cr0 & kCr0Pg) && _machine.vm().ram_base() == 0) {
        const uint64_t low_ram = _machine.vm().ram_low_size();
        const uint64_t limit = std::min<uint64_t>(low_ram, Vga::kWindow);
        uint8_t* const ram = limit >= 4 ? _machine.vm().ram_at(0, limit) : nullptr;
        if (ram && _machine.vm().at(0, limit) == ram) {
            _state.direct_ram = ram;
            _state.direct_end = static_cast<uint32_t>(limit - 3u);
            _state.code_map = _jit.code_map(low_ram);
            _state.page_map = _jit.page_map(low_ram);
            shape.direct |= 1u;
        }
        constexpr uint64_t kHighBase = 0x100000;
        if (low_ram > kHighBase + 4u && low_ram <= 0xFFFFFFFFull) {
            const uint64_t high_bytes = low_ram - kHighBase;
            uint8_t* const high = _machine.vm().ram_at(kHighBase, high_bytes);
            if (high && _machine.vm().at(kHighBase, high_bytes) == high) {
                if (!_state.direct_ram) _state.direct_ram = high - kHighBase;
                _state.high_end = static_cast<uint32_t>(low_ram - 3u);
                _state.code_map = _jit.code_map(low_ram);
                _state.page_map = _jit.page_map(low_ram);
                shape.direct |= 2u;
            }
        }
        if (vga_planes) {
            _state.vga_direct = _machine.vga().direct();
            shape.direct |= 4u;
        }
    } else if ((_g.cr0 & kCr0Pg) && _mode == 4 && _machine.vm().ram_size() > 0) {
        (void)_jit.code_map(_machine.vm().ram_size());
    }
    if (_machine.vm().software() && !(_g.cr0 & kCr0Ts)) shape.direct |= 8u;
    _state.dispatch = _jit.dispatch_table();
    _state.dispatch_tag = _jit.dispatch_tag_for(static_cast<uint32_t>(_g.cs.base), _g.cs.limit, shape);
    _shape = shape;
    save_cache();
}

// The translated region at a decoded instruction, or nullptr
Region* Interpreter::region(Cached& c, bool backedge) {
    if ((_mode == 8 && sizeof(uintptr_t) < 8) || !_hot || (_g.rflags & kEflagsTf)) return nullptr;
    const uint64_t va = c.va;
    const uint64_t base = _mode == 8 ? 0ull : static_cast<uint32_t>(_g.cs.base);
    const uint64_t cr3 = (_g.cr0 & kCr0Pg) ? _g.cr3 : 0ull;
    if (c.region && (!(c.shape == _shape) || c.region->base != base || c.cr3 != cr3)) c.region = nullptr, c.checked_gen = 0;
    const uint32_t tgen = _jit.translate_gen();
    if (!c.region && c.checked_gen != tgen) {
        c.checked_gen = tgen;
        if (_jit.maybe_has_va(va)) {
            c.region = _jit.find(va);
            if (c.region) c.shape = _shape, c.cr3 = cr3;
        }
    }
    if (!c.region) {
        c.hits += backedge ? 8u : 1u;
        if (c.hits >= _hot) {
            c.hits = 0;
            c.region = _jit.translate(va);
            c.checked_gen = _jit.translate_gen();
            if (c.region) c.shape = _shape, c.cr3 = cr3;
        }
    }
    return c.region && _jit.enter(*c.region) ? c.region : (c.region = nullptr);
}

// False if it did nothing
bool Interpreter::run_region(Region& r, uint32_t& instructions) {
    const uint64_t rip = _g.rip;
    const int32_t start = _state.budget;
    const auto* const vga_d = static_cast<const Vga::Direct*>(_state.vga_direct);
    if (vga_d && vga_d->dirty) vga_d->dirty = 0, _machine.vga().note_dirty();
    _state.irq_pending = (!_linux_user && (_machine.irq_pending() || _cpu.lapic().pending() >= 0)) ? 1u : 0u;
    _pf_fault = false;
    _jit.exec(r, _state);
    if (vga_d && vga_d->dirty) _device = _vga_device = true;
    const Region* const last_region = _state.region;
    _state.region = nullptr;
    if (_state.retry && !_pf_fault) {
        Region* const fail_r = last_region ? const_cast<Region*>(last_region) : &r;
        if (!fail_r->no_bail && (fail_r->shape.direct & 3u) == 3u && ++fail_r->retries == 16u) _jit.evict_dispatch(*fail_r);
    }
    const uint32_t looped = static_cast<uint32_t>(start - _state.budget);
    instructions = looped + r.blocks[0].count;
    _jit.account(r, last_region, instructions);
    return _g.rip != rip || looped > 0;
}

bool Interpreter::run(uint64_t until, bool masked, abi::x86::VmRegs* preloaded, uint32_t initial_linger) {
    _access_fault = false;
    if (preloaded) _g = *preloaded;
    else if (!_cpu.get_regs(_g)) return false;
    if (masked && (_g.rflags & kEflagsIf)) return false;
    _linux_user = _machine.firmware() && _machine.firmware()->linux_user();
    // The CPU would not tell of a POPF in ring 3 that lets interrupts in again.
    const bool ring3 = (_g.cr0 & kCr0Pe) && (_g.ss.attrib >> 5 & 3u) == 3 && ports_allowed();
    _insns.resize(kInsns);
    _mode = (_g.efer & kEferLma) && (_g.cs.attrib & kSegLong) ? 8 : _g.cs.attrib & kSegDefault32 ? 4 : 2;
    _stack = _mode == 8 ? 8 : _g.ss.attrib & kSegDefault32 ? 4 : 2;
    const uint32_t map_gen = _machine.vm().map_generation();
    const bool hw_vm = !_machine.vm().software();
    const bool hw_unchanged = hw_vm && _hw_last_valid && map_gen == _hw_last_map_gen && memcmp(&_g, &_hw_last_g, sizeof(_g)) == 0;
    const bool paging_changed = ((_g.cr0 ^ _tlb_cr0) & (kCr0Pg | kCr0Wp)) != 0 || _g.cr3 != _tlb_cr3 ||
                                ((_g.cr4 ^ _tlb_cr4) & (kCr4Pse | kCr4Pae | kCr4Pge | kCr4Smep | kCr4Smap)) != 0 ||
                                ((_g.efer ^ _tlb_efer) & (kEferLma | kEferNxe)) != 0;
    if (_pages[0].empty() || paging_changed ||
        (_state.tlb_ready && _state.tlb_is64 != ((_mode == 8) && (sizeof(uintptr_t) == 8)))) {
        _tlb_cr0 = _g.cr0, _tlb_cr3 = _g.cr3, _tlb_cr4 = _g.cr4, _tlb_efer = _g.efer;
        flush();
        _hw_jit_stale = false;
    } else if (map_gen != _tlb_map_gen) {
        _tlb_cr0 = _g.cr0;
        flush_tlb();
        if (_jit.has_code_bytes(Vga::kWindow, 0x50000u)) {
            _jit.invalidate_code();
            _hw_jit_stale = false;
        } else {
            _hw_jit_stale = hw_vm;
        }
    } else if (hw_vm && !hw_unchanged) {
        if (_g.cr0 & kCr0Pg) flush_tlb();
        _tlb_cr0 = _g.cr0;
        _hw_jit_stale = true;
    } else if (_g.cr0 != _tlb_cr0) {
        _tlb_cr0 = _g.cr0;
    }
    _last = false, _ok = true, _pf_fault = false, _fault = false;
    update_cpl();
    set_shape();

    bool any = false, alone = false, probe_jit = true, backedge = false; // alone: the next instruction is one that its region could not carry out
    const bool shared = _machine.cpus() > 1, continuous = _machine.vm().software();
    const bool kernel_pm = continuous && (!_machine.firmware() || (!_machine.firmware()->linux_user() && !_machine.firmware()->protected_mode()));
    const int32_t normal = _jit.budget(1), hot = _jit.budget(2);
    int32_t jit_budget = normal, jit_hot_budget = hot;
    uint32_t clock_limit = continuous ? kSoftClock : kClock;
    // A long translated loop can run past a DOS timer interrupt and miss retrace.
    // Bound both the region and the interval between clock reads near IRQ0.
    const bool dos_timer = continuous && !_linux_user && _machine.firmware() && !_machine.has_apic() && !_machine.cycles_per_ms();
    auto adjust_budget = [&](uint64_t now) {
        const uint64_t due = _machine.retrace_pit_ns(now);
        const uint64_t left = due > now ? due - now : 0;
        const int32_t limit = left <= 2'000'000 ? 4096 : left <= 6'000'000 ? 16384 : hot;
        jit_budget = std::min(normal, limit);
        jit_hot_budget = limit;
        clock_limit = std::min(kSoftClock, static_cast<uint32_t>(limit));
    };
    if (dos_timer && _machine.vga_polling()) adjust_budget(now_ns());
    const uint32_t vga_linger = _machine.vga().is_planes_view() ? 4096u : kLinger;
    const uint32_t dev_linger = initial_linger ? initial_linger : kLinger;
    auto clear_hw_stale = [&]() {
        _hw_jit_stale = false;
        if ((_g.cr0 & kCr0Pg) || !_jit.reverify_hw_live()) _jit.invalidate_verified();
    };
    // A single-byte DSP probe needs a few instructions to arm its IRQ flag.
    // Keep its short polling loop out of the JIT until the next device tick.
    constexpr uint32_t kDmaTurnaround = 16;
    bool sti_shadow = false;
    uint32_t turnaround = _machine.single_irq_pending() ? kDmaTurnaround : 0;
    for (uint32_t left = dev_linger, clock = 0; (continuous || left) && !_last && !_machine.stopped();) {
        const bool shadowed = sti_shadow;
        sti_shadow = false;
        if (turnaround || shadowed) alone = true;
        uint32_t n = 1;
        _device = _vga_device = false;
        Region* r = nullptr;
        const uint64_t cs_base = _mode == 8 ? 0ull : static_cast<uint32_t>(_g.cs.base);
        const uint64_t cur_va = _mode == 8 ? _g.rip : static_cast<uint32_t>(cs_base + _g.rip);
        const bool jit_ok = !alone && (_mode != 8 || sizeof(uintptr_t) == 8) && _hot && !(_g.rflags & kEflagsTf) && (_mode == 8 || _g.rip <= _g.cs.limit);
        const bool cur_has_va = jit_ok && _jit.maybe_has_va(cur_va);
        if (cur_has_va) {
            if (__builtin_expect(_hw_jit_stale, 0)) clear_hw_stale();
            const uint64_t cr3 = (_g.cr0 & kCr0Pg) ? _g.cr3 : 0ull;
            r = _jit.enter_fast(cur_va, cs_base, _shape, cr3, _g.cs.limit, jit_budget, jit_hot_budget, _state);
        }
        if (r) {
            any |= run_region(*r, n);
            probe_jit = true, backedge = !_state.retry && _state.budget > 0;
            if (_state.retry && kernel_pm && (_g.cr0 & kCr0Pe) && _pf_fault) {
                if (_state.flags) _state.settle();
                _cr2 = _pf_va;
                const uint32_t err = _pf_err;
                _pf_fault = false;
                if (deliver_pm(kVecPf, true, err, _g.rip)) {
                    any = true;
                    continue;
                }
            }
            alone = _state.retry;
        } else {
            _pf_fault = false, _fault = false;
            Cached* const c = fetch();
            if (!c) {
                if (kernel_pm && (_g.cr0 & kCr0Pe)) {
                    if (_pf_fault) {
                        _cr2 = _pf_va;
                        const uint32_t err = _pf_err;
                        _pf_fault = false;
                        if (deliver_pm(kVecPf, true, err, _g.rip)) {
                            any = true, probe_jit = true, backedge = false;
                            continue;
                        }
                    } else if (_fault) {
                        const uint32_t vec = _fault_vec, err = _fault_err;
                        const bool has_err = _fault_has_err;
                        _fault = false;
                        if (deliver_pm(vec, has_err, err, _g.rip)) {
                            any = true, probe_jit = true, backedge = false;
                            continue;
                        }
                    }
                }
                break;
            }
            const bool has_va = (jit_ok && c->va == cur_va) ? cur_has_va : _jit.maybe_has_va(c->va);
            const bool do_probe = !alone && (probe_jit || has_va);
            const bool was_alone = alone;
            if (do_probe && __builtin_expect(_hw_jit_stale, 0) && (has_va || c->hits + (backedge ? 8u : 1u) >= _hot)) clear_hw_stale();
            r = do_probe ? region(*c, backedge) : nullptr;
            alone = false, backedge = false;
            if (r) {
                _state.budget = r->tier >= 2 ? jit_hot_budget : jit_budget;
                any |= run_region(*r, n);
                probe_jit = true, backedge = !_state.retry && _state.budget > 0;
                if (_state.retry && kernel_pm && (_g.cr0 & kCr0Pe) && _pf_fault) {
                    if (_state.flags) _state.settle();
                    _cr2 = _pf_va;
                    const uint32_t err = _pf_err;
                    _pf_fault = false;
                    if (deliver_pm(kVecPf, true, err, _g.rip)) {
                        any = true;
                        continue;
                    }
                }
                alone = _state.retry;
            } else {
                if (_state.flags) _state.settle();
                const Insn& ci = c->insn;
                const uint64_t prev_rip = _g.rip;
                const bool no_trap = ci.op == 0xCC || ci.op == 0xCD || ci.op == 0xCE || ci.op == 0x17 ||
                                     (ci.op == 0x8E && (ci.reg & 7u) == 2) || ci.op == (kOp0F | 0xB2);
                const bool trap = continuous && !(_g.cr0 & kCr0Pe) && (_g.rflags & kEflagsTf) && !no_trap;
                const bool trap_pm = kernel_pm && (_g.cr0 & kCr0Pe) && (_g.rflags & kEflagsTf) && !no_trap;
                _pf_fault = false, _fault = false;
                const bool enables_if = continuous && ci.op == 0xFB && !(_g.rflags & kEflagsIf);
                if (!attempt(ci)) {
                    if (kernel_pm && (_g.cr0 & kCr0Pe)) {
                        if (_pf_fault) {
                            _cr2 = _pf_va;
                            const uint32_t err = _pf_err;
                            _pf_fault = false;
                            if (deliver_pm(kVecPf, true, err, _g.rip)) {
                                any = true, probe_jit = true;
                                continue;
                            }
                        } else if (_fault) {
                            const uint32_t vec = _fault_vec, err = _fault_err;
                            const bool has_err = _fault_has_err;
                            _fault = false;
                            if (deliver_pm(vec, has_err, err, _g.rip)) {
                                any = true, probe_jit = true;
                                continue;
                            }
                        }
                    } else if (continuous && !(_g.cr0 & kCr0Pe) && _fault) {
                        const uint32_t vec = _fault_vec;
                        _fault = false, _ok = true;
                        const uint16_t to_ip = static_cast<uint16_t>(load(vec * 4u, 2));
                        const uint16_t to_cs = static_cast<uint16_t>(load(vec * 4u + 2u, 2));
                        if (to_ip | to_cs) {
                            const uint64_t saved_sp = _g.rsp;
                            push(2, _g.rflags & 0xFFFFu);
                            push(2, _g.cs.selector);
                            push(2, _g.rip & 0xFFFFu);
                            if (_ok && load_seg(kCs, to_cs)) {
                                _g.rflags &= ~(kEflagsIf | kEflagsTf);
                                _g.rip = to_ip;
                                any = true, probe_jit = true, _last = true;
                                continue;
                            }
                            if (!_ok) _g.rsp = saved_sp, _fault = false;
                        }
                    }
                    break;
                }
                any = true;
                sti_shadow = enables_if;
                const bool jumped = _g.rip != prev_rip + ci.len;
                probe_jit = was_alone || jumped || flow(ci) != Flow::kPlain;
                backedge = jumped && _g.rip <= prev_rip && flow(ci) == Flow::kBranch;
                if (trap) {
                    const uint16_t to_ip = static_cast<uint16_t>(load(4u, 2));
                    const uint16_t to_cs = static_cast<uint16_t>(load(6u, 2));
                    push(2, _g.rflags & 0xFFFFu);
                    push(2, _g.cs.selector);
                    push(2, _g.rip & 0xFFFFu);
                    if (_ok && load_seg(kCs, to_cs)) {
                        _g.rflags &= ~(kEflagsIf | kEflagsTf);
                        _g.rip = to_ip;
                        _last = true;
                    }
                } else if (trap_pm) {
                    _dr[6] |= 1ull << 14; // DR6.BS single-step trap
                    (void)deliver_pm(1u, false, 0, _g.rip);
                    _last = true;
                }
            }
        }
        if (!continuous) {
            if (_vga_device) left = vga_linger;
            else if (_device) left = left < dev_linger ? dev_linger : left;
            else if (ring3 && !(_g.rflags & kEflagsIf)) { if (left < 16u) left = 16u; }
            else left -= std::min(left, n);
        }
        clock += n;
        _executed += n;
        // STI sets IF immediately, but a pending IRQ must wait for one more
        // instruction. Keep that instruction in this run even at a budget boundary.
        if (sti_shadow && !_last) continue;
        if (shadowed && (_g.rflags & kEflagsIf) && (_machine.irq_pending() || _cpu.lapic().pending() >= 0)) break;
        if (shared || (_g.rflags & kEflagsTf)) break;
        if (turnaround) {
            if (!--turnaround) break;
            continue;
        } else if (_device && _machine.single_irq_pending()) {
            turnaround = kDmaTurnaround;
            continue;
        }
        const uint32_t cyc = _machine.cycles_per_ms();
        if (cyc && _executed >= cyc) break;
        if (clock >= clock_limit) {
            if (until != kNever || !_linux_user) {
                const bool irq_en = (_g.rflags & kEflagsIf) != 0;
                if (irq_en && (_machine.pic_pending() || _cpu.lapic().pending() >= 0)) break;
                const uint64_t tick_due = irq_en ? _machine.next_tick_ns() : kNever;
                const uint64_t lapic_due = irq_en ? _cpu.lapic().deadline() : kNever;
                if (until != kNever || tick_due != kNever || lapic_due != kNever) {
                    const uint64_t now = now_ns();
                    if (now >= until || now >= tick_due || now >= lapic_due) break;
                    if (dos_timer && _machine.vga_polling()) adjust_budget(now);
                }
            }
            clock = 0;
        }
    }
    if (_state.flags) _state.settle();
    if (hw_vm) _hw_last_g = _g, _hw_last_map_gen = map_gen, _hw_last_valid = true;
    return any && _cpu.set_regs(_g);
}

} // namespace vrtl
