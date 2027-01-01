// vrtl: memory accesses of translated code
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#ifdef GPU_HAVE_RIVR_JIT
#include "jit_lower.h"
#include "vga.h"

#include <stddef.h>

namespace vrtl {

Value Lowering::seg_relative(Seg seg, Value offset) {
    // Offsets below first wrap above the valid span. Only bias the bounds check.
    return _seg_first[seg] ? _b.zext(_b.op(::Op::Sub, offset, _seg_first[seg]), 4) : offset;
}

Value Lowering::seg_base(Seg seg) {
    return (_seg_written >> seg & 1u) ? kept(4, offsetof(JitState, segments) + seg * sizeof(JitState::Segment) + offsetof(JitState::Segment, base)) : _seg_base[seg];
}

// Goes to slow unless it is direct RAM (non-paged, SMC-safe) or RAM within one page that JitState::lines has.
Value Lowering::access(Seg seg, Value offset, uint32_t bytes, bool write, Block* slow) {
    if (_mode64) {
        Value va = offset;
        if (seg == kFs || seg == kGs) {
            const size_t off = offsetof(JitState, g) + (seg == kFs ? offsetof(abi::x86::VmRegs, fs) : offsetof(abi::x86::VmRegs, gs)) + offsetof(abi::x86::VmSeg, base);
            va = _b.op(::Op::Add, offset, kept(8, off));
        }
        if (_shape.direct & 16u) {
            Block* const in_arena = _b.block();
            const Value lim = bytes == 1 ? _arena_size : bytes <= 4 ? _arena_end4 : _b.op(::Op::Sub, _arena_size, _b.c64(bytes - 1u));
            _b.br(is(::Op::LtU, va, lim), in_arena, slow, RirBuilder::kAlways);
            _b.bb = in_arena;
            if (write) {
                Block* const clean = _b.block();
                Value mark = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, va, _b.c(JitState::kPageShift))));
                if (bytes > 16) {
                    const Value last = _b.op(::Op::Add, va, _b.c64(bytes - 1u));
                    const Value mark2 = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, last, _b.c(JitState::kPageShift))));
                    mark = _b.op(::Op::Or, mark, mark2);
                }
                _b.br(is(::Op::Eq, mark, _b.c(0)), clean, slow, RirBuilder::kAlways);
                _b.bb = clean;
            }
            return (_shape.direct & 32u) ? _b.op(::Op::Add, _direct_ram, va) : va;
        }
        static_assert(sizeof(JitState::Line64) == 32);
        const Value index = _b.op(::Op::And, _b.op(::Op::ShrL, va, _b.c(JitState::kPageShift - 5u)), _b.c((JitState::kLines64 - 1u) << 5));
        const Value line = _b.op(::Op::Add, _lines_base, index);
        const Value tag = _b.load(8, _b.at(line, write ? offsetof(JitState::Line64, store) : offsetof(JitState::Line64, load)));
        const Value last = bytes == 1 ? va : _b.op(::Op::Add, va, _b.c64(bytes - 1u));
        const Value page = _b.op(::Op::And, last, _b.c64(~uint64_t{(1u << JitState::kPageShift) - 1u}));
        Block* const fast = _b.block();
        _b.br(is(::Op::Eq, tag, page), fast, slow, RirBuilder::kAlways);
        _b.bb = fast;
        return _b.op(::Op::Add, _b.load(8, _b.at(line, offsetof(JitState::Line64, host))), va);
    }
    Value va = offset;
    if (_shape.direct & 16u) {
        if (!(_shape.flat >> seg & 1u)) va = _b.sum(offset, seg_base(seg));
        const Value va_w = _b.zext(va, 4);
        Block* const in_arena = _b.block();
        const Value lim = bytes == 1 ? _arena_size : bytes <= 4 ? _arena_end4 : _b.op(::Op::Sub, _arena_size, _b.word(bytes - 1u));
        _b.br(is(::Op::LtU, va_w, lim), in_arena, slow, RirBuilder::kAlways);
        _b.bb = in_arena;
        if (write) {
            Block* const clean = _b.block();
            Value mark = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, va_w, _b.c(JitState::kPageShift))));
            if (bytes > 16) {
                const Value last = _b.op(::Op::Add, va_w, _b.word(bytes - 1u));
                const Value mark2 = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, last, _b.c(JitState::kPageShift))));
                mark = _b.op(::Op::Or, mark, mark2);
            }
            _b.br(is(::Op::Eq, mark, _b.c(0)), clean, slow, RirBuilder::kAlways);
            _b.bb = clean;
        }
        return _b.op(::Op::Add, _direct_ram, va_w);
    }
    if (write && seg == kCs && (_shape.flat >> seg & 1u)) {
        Block* const never = _b.block();
        _b.br(is(::Op::Ne, _b.c(0), _b.c(0)), never, slow, RirBuilder::kNever);
        _b.bb = never;
        return _b.word(0);
    }
    if (!(_shape.flat >> seg & 1u)) {
        Block* const inside = _b.block();
        const Value end = (_shape.direct & 64u) ? _b.c(0xFFFDu) : (write ? _seg_store_end[seg] : _seg_load_end[seg]);
        const Value relative = seg_relative(seg, offset);
        if (bytes <= 4) {
            _b.br(is(::Op::LtU, relative, end), inside, slow, RirBuilder::kAlways);
        } else {
            Block* const no_wrap = _b.block();
            const Value extra = _b.c(bytes - 4u);
            _b.br(is(::Op::LtU, extra, end), no_wrap, slow, RirBuilder::kAlways);
            _b.bb = no_wrap;
            _b.br(is(::Op::LtU, relative, _b.op(::Op::Sub, end, extra)), inside, slow, RirBuilder::kAlways);
        }
        _b.bb = inside;
        va = _b.sum(offset, seg_base(seg));
    }
    const bool known = va->op == ::Op::Const && is_const_direct32_ram(static_cast<uint32_t>(va->imm), bytes);
    if (!(_shape.flat & JitShape::kPagesBehind) || known) return in_ranges(va, bytes, write, slow);
    Block *const behind = _b.block(), *const join = _b.block();
    const Value ram = in_ranges(va, bytes, write, behind);
    _b.br(join);
    _b.bb = behind;
    const Value paged = in_pages(va, bytes, write, slow);
    _b.br(join);
    _b.bb = join;
    const Value v = _b.f->newInst(::Op::Phi, IT_W, join);
    addArg(v, ram), addArg(v, paged);
    return _b.add(v);
}

// The host's address of RAM in the ranges that need no page, or by its page if there are none
Value Lowering::in_ranges(Value va, uint32_t bytes, bool write, Block* slow) {
    if (_shape.mode == 4 && (_shape.direct & 3u) == 3u) {
        if (va->op == ::Op::Const && is_const_direct32_ram(static_cast<uint32_t>(va->imm), bytes)) {
            const uint32_t cva = static_cast<uint32_t>(va->imm);
            if (write) {
                Block *const clean = _b.block(), *const chk_granule = _b.block();
                const uint32_t pg0 = cva >> JitState::kPageShift;
                Value pmark = _b.load(1, _b.at(_page_map, pg0));
                if (bytes > 16) {
                    const uint32_t pg1 = (cva + bytes - 1u) >> JitState::kPageShift;
                    if (pg1 != pg0) pmark = _b.op(::Op::Or, pmark, _b.load(1, _b.at(_page_map, pg1)));
                }
                _b.br(is(::Op::Eq, pmark, _b.c(0)), clean, chk_granule, RirBuilder::kAlways);
                _b.bb = chk_granule;
                const Value cmap = kept(sizeof(uintptr_t), offsetof(JitState, code_map));
                const uint32_t g0 = cva >> Jit::kCodeGranuleShift;
                const uint32_t g1 = bytes > 4 ? ((cva + bytes - 1u) >> Jit::kCodeGranuleShift) : g0;
                Value gmark = _b.load(1, _b.at(cmap, g0));
                for (uint32_t g = g0 + 1u; g <= g1; ++g)
                    gmark = _b.op(::Op::Or, gmark, _b.load(1, _b.at(cmap, g)));
                _b.br(is(::Op::Eq, gmark, _b.c(0)), clean, slow, RirBuilder::kAlways);
                _b.bb = clean;
            }
            return _b.at(_direct_ram, cva);
        }
        // 32-bit flat/DPMI code: single-branch fast path for high RAM [0x100000, ram_size), cold check for low RAM [0, 0xA0000).
        Block *const in_ram = _b.block(), *const chk_low = _b.block();
        const Value rel = _b.zext(_b.op(::Op::Sub, va, _b.c(0x100000u)), 4);
        const Value hspan = bytes <= 4 ? _high_span
                                       : _b.select(is(::Op::LtU, _high_span, _b.c(bytes - 4u)), _b.c(0), _b.op(::Op::Sub, _high_span, _b.c(bytes - 4u)));
        _b.br(is(::Op::LtU, rel, hspan), in_ram, chk_low, RirBuilder::kAlways);
        _b.bb = chk_low;
        const Value dend = kept(4, offsetof(JitState, direct_end));
        const Value low_lim = bytes <= 4 ? dend
                                         : _b.select(is(::Op::LtU, dend, _b.c(bytes - 4u)), _b.c(0), _b.op(::Op::Sub, dend, _b.c(bytes - 4u)));
        _b.br(is(::Op::LtU, va, low_lim), in_ram, slow, RirBuilder::kNever);
        _b.bb = in_ram;
        if (write) {
            Block *const clean = _b.block(), *const chk_granule = _b.block();
            Value pmark = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, va, _b.c(JitState::kPageShift))));
            if (bytes > 16) {
                const Value pmark2 = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, _b.sum(va, _b.c(bytes - 1u)), _b.c(JitState::kPageShift))));
                pmark = _b.op(::Op::Or, pmark, pmark2);
            }
            _b.br(is(::Op::Eq, pmark, _b.c(0)), clean, chk_granule, RirBuilder::kAlways);
            _b.bb = chk_granule;
            const Value cmap = kept(sizeof(uintptr_t), offsetof(JitState, code_map));
            Value gmark = _b.load(1, _b.op(::Op::Add, cmap, _b.op(::Op::ShrL, va, _b.c(Jit::kCodeGranuleShift))));
            if (bytes > 4) {
                for (uint32_t off = 16; off < bytes - 1u; off += 16)
                    gmark = _b.op(::Op::Or, gmark, _b.load(1, _b.op(::Op::Add, cmap, _b.op(::Op::ShrL, _b.sum(va, _b.c(off)), _b.c(Jit::kCodeGranuleShift)))));
                const Value gmark2 = _b.load(1, _b.op(::Op::Add, cmap, _b.op(::Op::ShrL, _b.sum(va, _b.c(bytes - 1u)), _b.c(Jit::kCodeGranuleShift))));
                gmark = _b.op(::Op::Or, gmark, gmark2);
            }
            _b.br(is(::Op::Eq, gmark, _b.c(0)), clean, slow, RirBuilder::kAlways);
            _b.bb = clean;
        }
        return _b.op(::Op::Add, _direct_ram, va);
    }
    if (_shape.direct & 1u) {
        Block* const in_ram = _b.block();
        const Value lim = bytes <= 4 ? _direct_end
                                     : _b.select(is(::Op::LtU, _direct_end, _b.c(bytes - 4u)), _b.c(0), _b.op(::Op::Sub, _direct_end, _b.c(bytes - 4u)));
        _b.br(is(::Op::LtU, va, lim), in_ram, slow, RirBuilder::kAlways);
        _b.bb = in_ram;
        if (write) {
            Block *const clean = _b.block(), *const chk_granule = _b.block();
            Value pmark = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, va, _b.c(JitState::kPageShift))));
            if (bytes > 16) {
                const Value pmark2 = _b.load(1, _b.op(::Op::Add, _page_map, _b.op(::Op::ShrL, _b.sum(va, _b.c(bytes - 1u)), _b.c(JitState::kPageShift))));
                pmark = _b.op(::Op::Or, pmark, pmark2);
            }
            _b.br(is(::Op::Eq, pmark, _b.c(0)), clean, chk_granule, RirBuilder::kAlways);
            _b.bb = chk_granule;
            const Value cmap = kept(sizeof(uintptr_t), offsetof(JitState, code_map));
            Value gmark = _b.load(1, _b.op(::Op::Add, cmap, _b.op(::Op::ShrL, va, _b.c(Jit::kCodeGranuleShift))));
            if (bytes > 4) {
                for (uint32_t off = 16; off < bytes - 1u; off += 16)
                    gmark = _b.op(::Op::Or, gmark, _b.load(1, _b.op(::Op::Add, cmap, _b.op(::Op::ShrL, _b.sum(va, _b.c(off)), _b.c(Jit::kCodeGranuleShift)))));
                const Value gmark2 = _b.load(1, _b.op(::Op::Add, cmap, _b.op(::Op::ShrL, _b.sum(va, _b.c(bytes - 1u)), _b.c(Jit::kCodeGranuleShift))));
                gmark = _b.op(::Op::Or, gmark, gmark2);
            }
            _b.br(is(::Op::Eq, gmark, _b.c(0)), clean, slow, RirBuilder::kAlways);
            _b.bb = clean;
        }
        return _b.op(::Op::Add, _direct_ram, va);
    }
    return in_pages(va, bytes, write, slow);
}

Value Lowering::in_pages(Value va, uint32_t bytes, bool write, Block* slow) {
    static_assert(sizeof(JitState::Line) == 16);
    const Value index = _b.op(::Op::And, _b.op(::Op::ShrL, va, _b.c(JitState::kPageShift - 4u)), _b.c((JitState::kLines - 1u) << 4));
    const Value line = _b.op(::Op::Add, _lines_base, index);
    const Value tag = _b.load(4, _b.at(line, write ? offsetof(JitState::Line, store) : offsetof(JitState::Line, load)));
    const Value last = bytes == 1 ? va : _b.sum(va, _b.c(bytes - 1u)), page = _b.op(::Op::And, last, _b.c(0u - (1u << JitState::kPageShift)));
    Block* const fast = _b.block();
    // Check the virtual mapping before consulting the physical code map.
    // Its granules cover all possible four-byte stores starting in them.
    if (write && bytes <= 4 && _shape.mode == 4 && !(_shape.direct & (1u | 2u | 16u))) {
        Block *const check = _b.block(), *const mapped = _b.block(), *const lookup = _b.block();
        _b.br(is(::Op::Eq, tag, page), fast, check, RirBuilder::kAlways);
        _b.bb = check;
        _b.br(is(::Op::Eq, _b.op(::Op::And, tag, _b.c(4095)), _b.c(1)), mapped, slow);
        _b.bb = mapped;
        _b.br(is(::Op::Eq, _b.load(4, _b.at(line, offsetof(JitState::Line, load))), page), lookup, slow);
        _b.bb = lookup;
        const Value cmap = kept(sizeof(uintptr_t), offsetof(JitState, paged_code_map));
        const Value physical = _b.op(::Op::Or, tag, _b.op(::Op::And, va, _b.c(4095)));
        const Value mark = _b.load(1, _b.op(::Op::Add, cmap, _b.op(::Op::ShrL, physical, _b.c(Jit::kCodeGranuleShift))));
        _b.br(is(::Op::Eq, mark, _b.c(0)), fast, slow);
    } else {
        _b.br(is(::Op::Eq, tag, page), fast, slow, RirBuilder::kAlways);
    }
    _b.bb = fast;
    return _b.op(::Op::Add, _b.load(sizeof(uintptr_t), _b.at(line, offsetof(JitState::Line, host))), va);
}

// emit(any) makes the access, on a strict host twice: for an address that fits and with `any` for others
template <typename Emit> Value Lowering::at_any(uint32_t bytes, Value at, bool strict, Emit emit) {
    if (!strict || bytes == 1) return emit(false);
    if (at->op == ::Op::Add && at->args[0] == _direct_ram && at->args[1]->op == ::Op::Const) return emit((at->args[1]->imm & (bytes - 1u)) != 0);
    Block *const fits = _b.block(), *const odd = _b.block(), *const join = _b.block();
    _b.br(is(::Op::Eq, _b.op(::Op::And, at, _b.c(bytes - 1u)), _b.c(0)), fits, odd, RirBuilder::kAlways);
    _b.bb = fits;
    const Value a = emit(false);
    _b.br(join);
    _b.bb = odd;
    const Value b = emit(true);
    _b.br(join);
    _b.bb = join;
    if (!a) return nullptr;
    const Value v = _b.f->newInst(::Op::Phi, a->ty, join);
    addArg(v, a), addArg(v, b);
    return _b.add(v);
}

Value Lowering::guest_load(uint32_t bytes, Value at) {
    return at_any(bytes, at, _strict & kStrictWords, [&](bool any) { return swapped(_b.load(bytes, at, any), bytes); });
}

void Lowering::guest_store(uint32_t bytes, Value at, Value v) {
    v = swapped(v, bytes);
    at_any(bytes, at, _strict & kStrictWords, [&](bool any) { return _b.store(bytes, at, v, any), nullptr; });
}

Value Lowering::load(Seg seg, Value offset, uint32_t bytes) {
    auto emit_ld = [&](Value addr, Block* trap_bb) {
        return _use_traps ? swapped(_b.load_trap(bytes, addr, trap_bb), bytes) : guest_load(bytes, addr);
    };
    if (!(_shape.direct & 3u) || ((_shape.direct & 3u) == 3u && !_region.no_bail)) {
        Block* const rbb = retry();
        return emit_ld(access(seg, offset, bytes, false, rbb), rbb);
    }
    Block *const slow = _b.block(), *const join = _b.block();
    const Value fast = emit_ld(access(seg, offset, bytes, false, slow), slow);
    _b.br(join);
    _b.bb = slow;
    const Value called = call(Helper::kLoad, {_state, _b.c(seg), offset, _b.c(bytes)}, true);
    _b.br(kept(4, offsetof(JitState, failed)), retry(), join, RirBuilder::kNever);
    _b.bb = join;
    const Value v = _b.f->newInst(::Op::Phi, IT_W, join);
    addArg(v, fast), addArg(v, called);
    return _b.add(v);
}

void Lowering::store(Seg seg, Value offset, uint32_t bytes, Value v) {
    invalidate_cw_mem();
    auto emit_st = [&](Value addr, Block* trap_bb) {
        _use_traps ? _b.store_trap(bytes, addr, swapped(v, bytes), trap_bb) : guest_store(bytes, addr, v);
    };
    const bool bail = !(_shape.direct & 3u) || ((_shape.direct & 3u) == 3u && !_region.no_bail);
    const bool cs_ro_write = seg == kCs && (_shape.flat >> kCs & 1u) && !(_shape.direct & 16u);
    const bool flat = (_shape.flat >> seg & 1u) != 0 && !cs_ro_write;
    const bool const_ram = flat && offset->op == ::Op::Const && is_const_direct32_ram(static_cast<uint32_t>(offset->imm), bytes);
    const bool vga = !const_ram && !cs_ro_write && (_shape.direct & 4u) && seg != kSs && (bytes == 1 || bytes == 2 || bytes == 4);
    if (bail && !vga) {
        Block* const rbb = retry();
        emit_st(access(seg, offset, bytes, true, rbb), rbb);
        return;
    }
    Block *const slow = _b.block(), *const join = _b.block();
    emit_st(access(seg, offset, bytes, true, slow), slow);
    _b.br(join);
    _b.bb = slow;
    if (vga) {
        const uint32_t lim_idx = bytes == 1 ? 0 : bytes == 2 ? 1 : 2;
        Block *const vga_fast = _b.block(), *const call_slow = bail ? retry() : _b.block();
        Value va = offset;
        if (!flat) {
            Block* const seg_ok = _b.block();
            const Value send = (_shape.direct & 64u) ? _b.c(0xFFFDu) : _seg_store_end[seg];
            const Value relative = seg_relative(seg, offset);
            _b.br(is(::Op::LtU, relative, send), seg_ok, call_slow, RirBuilder::kAlways);
            _b.bb = seg_ok;
            va = _b.sum(offset, seg_base(seg));
        }
        const Value vd = _vga_direct ? _vga_direct : kept(sizeof(uintptr_t), offsetof(JitState, vga_direct));
        const Value ofs = _b.zext(_b.op(::Op::Sub, va, _b.c(Vga::kWindow)), 4);
        const Value lim = _vga_limit[lim_idx] ? _vga_limit[lim_idx] : _b.load(4, _b.at(vd, static_cast<uint32_t>(offsetof(Vga::Direct, limit) + lim_idx * 4u)));
        _b.br(is(::Op::LtU, ofs, lim), vga_fast, call_slow, RirBuilder::kAlways);
        _b.bb = vga_fast;
        const Value base = _vga_base ? _vga_base : _b.load(sizeof(uintptr_t), _b.at(vd, static_cast<uint32_t>(offsetof(Vga::Direct, base))));
        const Value dst = _b.op(::Op::Add, base, _b.op(::Op::Shl, ofs, _b.c(2)));
        const Value all_p = _vga_all_planes ? _vga_all_planes : _b.load(4, _b.at(vd, static_cast<uint32_t>(offsetof(Vga::Direct, all_planes))));
        Block *const vga_all = _b.block(), *const vga_one = _b.block(), *const vga_done = _b.block();
        _b.br(is(::Op::Ne, all_p, _b.c(0)), vga_all, vga_one);
        _b.bb = vga_one;
        for (uint32_t b = 0; b < bytes; ++b)
            _b.store(1, _b.at(dst, b * 4u), b ? _b.op(::Op::ShrL, v, _b.c(b * 8u)) : v);
        _b.br(vga_done);
        _b.bb = vga_all;
        for (uint32_t b = 0; b < bytes; ++b) {
            const Value bv = _b.zext(b ? _b.op(::Op::ShrL, v, _b.c(b * 8u)) : v, 1);
            _b.store(4, _b.at(dst, b * 4u), _b.op(::Op::Mul, bv, _b.c(0x01010101u)));
        }
        _b.br(vga_done);
        _b.bb = vga_done;
        _b.store(4, _b.at(vd, static_cast<uint32_t>(offsetof(Vga::Direct, dirty))), _b.c(1));
        _b.br(join);
        if (bail) {
            _b.bb = join;
            return;
        }
        _b.bb = call_slow;
    }
    keep_region();
    call(Helper::kStore, {_state, _b.c(seg), offset, _b.c(bytes), v}, false);
    _b.br(kept(4, offsetof(JitState, failed)), retry(), join, RirBuilder::kNever);
    _b.bb = join;
}

Value Lowering::f64_of(Value lo, Value hi) {
    constexpr uint32_t kHigh = abi::is_big_endian() ? 0 : 4;
    const Value slot = _x87_tmp_slot ? _x87_tmp_slot : _b.slot(8, 8);
    _b.store(4, _b.at(slot, 4u - kHigh), lo);
    _b.store(4, _b.at(slot, kHigh), hi);
    return _b.fload(8, slot);
}

Value Lowering::guest_fload(uint32_t bytes, Value at) {
    if (!abi::is_big_endian()) return at_any(bytes, at, _strict & kStrictFloats, [&](bool any) { return _b.fload(bytes, at, any); });
    if (bytes == 8 && !_b.wide) return f64_of(guest_load(4, at), guest_load(4, _b.at(at, 4)));
    return _b.bitcast(bytes == 8 ? IT_F64 : IT_F32, guest_load(bytes, at));
}

void Lowering::guest_fstore(uint32_t bytes, Value at, Value v) {
    if (!abi::is_big_endian()) {
        at_any(bytes, at, _strict & kStrictFloats, [&](bool any) { return _b.fstore(bytes, at, v, any), nullptr; });
        return;
    }
    if (bytes == 8 && !_b.wide) return guest_store(4, at, half_of(v, false)), guest_store(4, _b.at(at, 4), half_of(v, true));
    guest_store(bytes, at, _b.bitcast(IT_W, v));
}

Value Lowering::guest_vload(u8 ty, Value at) {
    const bool strict = _strict & kStrictWords;
    return at_any(16, at, strict, [&](bool any) {
        if (!RirBuilder::kFromEnd) return _b.vload(ty, at, strict && !any);
        const Value halves = _b.vunary(::Op::Bswap, IT_V64, _b.vload(IT_V64, at, strict && !any), 64);
        return _b.vunary(::Op::Bitcast, ty, _b.vswap(IT_V64, halves));
    });
}

void Lowering::guest_vstore(u8 ty, Value at, Value v) {
    const bool strict = _strict & kStrictWords;
    if (RirBuilder::kFromEnd) {
        v = _b.vunary(::Op::Bswap, IT_V64, _b.vswap(IT_V64, _b.vunary(::Op::Bitcast, IT_V64, v)), 64);
        ty = IT_V64;
    }
    at_any(16, at, strict, [&](bool any) { return _b.vstore(ty, at, v, strict && !any), nullptr; });
}

Value Lowering::load_f64(Seg seg, Value offset) {
    if (!(_shape.direct & 3u) || ((_shape.direct & 3u) == 3u && !_region.no_bail)) return guest_fload(8, access(seg, offset, 8, false, retry()));
    Block *const slow = _b.block(), *const join = _b.block();
    const Value fast = guest_fload(8, access(seg, offset, 8, false, slow));
    _b.br(join);
    _b.bb = slow;
    const Value lo = call(Helper::kLoad, {_state, _b.c(seg), offset, _b.c(4)}, true);
    Block* const hi_bb = _b.block();
    _b.br(kept(4, offsetof(JitState, failed)), retry(), hi_bb, RirBuilder::kNever);
    _b.bb = hi_bb;
    const Value hi = call(Helper::kLoad, {_state, _b.c(seg), _b.sum(offset, _b.c(4)), _b.c(4)}, true);
    Block* const ok_bb = _b.block();
    _b.br(kept(4, offsetof(JitState, failed)), retry(), ok_bb, RirBuilder::kNever);
    _b.bb = ok_bb;
    const Value called = f64_of(lo, hi);
    _b.br(join);
    _b.bb = join;
    const Value v = _b.f->newInst(::Op::Phi, IT_F64, join);
    addArg(v, fast), addArg(v, called);
    return _b.add(v);
}

void Lowering::store_f64(Seg seg, Value offset, Value v) {
    invalidate_cw_mem();
    if (!(_shape.direct & 3u) || ((_shape.direct & 3u) == 3u && !_region.no_bail)) return guest_fstore(8, access(seg, offset, 8, true, retry()), v);
    Block *const slow = _b.block(), *const join = _b.block();
    guest_fstore(8, access(seg, offset, 8, true, slow), v);
    _b.br(join);
    _b.bb = slow;
    keep_region();
    const Value lo = half_of(v, false), hi = half_of(v, true);
    call(Helper::kStore, {_state, _b.c(seg), offset, _b.c(4), lo}, false);
    Block* const hi_bb = _b.block();
    _b.br(kept(4, offsetof(JitState, failed)), retry(), hi_bb, RirBuilder::kNever);
    _b.bb = hi_bb;
    call(Helper::kStore, {_state, _b.c(seg), _b.sum(offset, _b.c(4)), _b.c(4), hi}, false);
    _b.br(kept(4, offsetof(JitState, failed)), retry(), join, RirBuilder::kNever);
    _b.bb = join;
}

Value Lowering::offset(const Insn& in) {
    Value a = nullptr;
    auto add = [&](Value v) { a = a ? _b.op(::Op::Add, a, v) : v; };
    if (in.rip) add(_b.c64(_insn->rip + in.len));
    if (in.base != kNoReg) add(gpr(in.base));
    if (in.index != kNoReg) add(in.scale ? _b.op(::Op::Shl, gpr(in.index), _b.c(in.scale)) : gpr(in.index));
    if (_insn->patched && in.disp_bytes) {
        const uint64_t va = _region.base + _insn->rip + in.len - in.imm_bytes - in.disp_bytes;
        if (!_mode64 && Jit::direct_field(_shape, va, _region.direct_end, _region.high_end)) {
            Value v = guest_load(in.disp_bytes, _b.op(::Op::Add, _direct_ram, _b.c(static_cast<uint32_t>(va))));
            add(in.disp_bytes < 4 ? _b.sext(v, in.disp_bytes) : v);
        } else {
            add(patched(in.disp));
        }
    } else if (in.disp || !a) {
        add(_mode64 ? _b.c64(static_cast<uint64_t>(in.disp)) : _b.c(static_cast<uint32_t>(in.disp)));
    }
    return _b.zext(a, in.address);
}

static bool is_u32(Value v) {
    if (!v) return false;
    if (v->op == ::Op::ZExt && v->imm <= 32) return true;
    if (v->op == ::Op::Load && v->size <= 4) return true;
    if (v->op == ::Op::And && v->args[1]->op == ::Op::Const && static_cast<uint64_t>(v->args[1]->imm) <= 0xFFFFFFFFull) return true;
    return false;
}

static uint32_t max_u8(Value v, bool wide) {
    if (!v) return 0xFFFFFFFFu;
    if (v->op == ::Op::ZExt) return v->imm == 8 ? 255u : (v->imm >= 32 ? max_u8(v->args[0], wide) : 0xFFFFFFFFu);
    if (v->op == ::Op::And && v->args[1]->op == ::Op::Const) {
        if (static_cast<uint64_t>(v->args[1]->imm) <= 255u) return static_cast<uint32_t>(v->args[1]->imm);
        return max_u8(v->args[0], wide);
    }
    if (v->op == ::Op::Load && v->size == 1) return 255u;
    if (v->op == ::Op::ShrL && v->args[1]->op == ::Op::Const) {
        const int64_t sh = v->args[1]->imm;
        if (sh >= (wide ? 56 : 24) && sh < (wide ? 64 : 32)) return 255u;
        if (wide && sh >= 24 && sh < 32 && is_u32(v->args[0])) return 255u;
    }
    return 0xFFFFFFFFu;
}

Value Lowering::cached_addr(const Insn& in, uint32_t bytes, bool write) {
    const bool direct32 = _shape.mode == 4 && (_shape.direct & 3u) == 3u;
    const bool direct32_nobail = direct32 && _region.no_bail;
    const bool real16 = (_shape.direct & 64u) != 0 && (_shape.direct & 1u) != 0;
    const bool const_ram = in.base == kNoReg && in.index == kNoReg && !in.rip && !(_insn && _insn->patched && in.disp_bytes) &&
                           (_shape.flat >> in.seg & 1u) && (!write || in.seg != kCs || (_shape.direct & 16u) != 0) &&
                           is_const_direct32_ram(static_cast<uint32_t>(in.disp), bytes);
    const bool direct32_ok = direct32 && (in.seg == kSs || const_ram || (!_region.no_bail && (!write || !(_shape.direct & 4u))));
    const bool real16_ok = real16 && (in.seg == kSs || (!_region.no_bail && (!write || !(_shape.direct & 4u))));
    const bool can_cache = !(_shape.direct & 3u) || direct32_ok || real16_ok;
    if (!can_cache || in.mod == 3 || in.rip || in.address != _shape.mode || (_insn && _insn->patched && in.disp_bytes)) return nullptr;
    const Value bv = in.base != kNoReg ? gpr(in.base) : nullptr;
    const Value iv = in.index != kNoReg ? gpr(in.index) : nullptr;
    const int64_t disp = in.disp;
    const bool hoist_seg_ok = in.seg == kSs || (!direct32_nobail && in.seg == kDs);
    if (_num_hoisted && !_env.no_hoist && in.base != kNoReg && hoist_seg_ok && (!real16 || in.index == kNoReg)) {
        const uint32_t idx_max = in.index == kNoReg ? 0u : max_u8(iv, _b.wide);
        if (idx_max <= 255u && in.scale <= 3) {
            const uint32_t need = (idx_max << in.scale) + bytes - 1u;
            for (uint32_t h = 0; h < _num_hoisted; ++h) {
                const HoistedBase& hb = _hoisted[h];
                if (write && !hb.write) continue;
                if (real16 && hb.seg != static_cast<uint8_t>(in.seg)) continue;
                const int64_t rel_disp = disp - hb.disp;
                if (hb.host && hb.base_reg == in.base && !(_env.dirty >> hb.base_reg & 1u) && rel_disp >= 0 &&
                    static_cast<uint64_t>(rel_disp) + need <= hb.span) {
                    auto compute_faddr = [&] {
                        Value faddr = rel_disp ? _b.at(hb.host, static_cast<uint32_t>(rel_disp)) : hb.host;
                        if (in.index != kNoReg) {
                            const Value scaled = in.scale ? _b.op(::Op::Shl, iv, _b.c(in.scale)) : iv;
                            faddr = _b.op(::Op::Add, faddr, scaled);
                        }
                        return faddr;
                    };
                    if (_env.hoist_ok >> h & 1u) return compute_faddr();
                    if ((_shape.direct & 16u) || direct32_ok || real16_ok || hb.span == 0) {
                        Block* const fast = _b.block();
                        _b.br(is(::Op::Ne, hb.host, _b.word(0)), fast, retry(), RirBuilder::kAlways);
                        _b.bb = fast;
                        _env.hoist_ok = static_cast<uint8_t>(_env.hoist_ok | (1u << h));
                        return compute_faddr();
                    }
                    Block *const fast = _b.block(), *const slow = _b.block(), *const join = _b.block();
                    _b.br(is(::Op::Ne, hb.host, _b.word(0)), fast, slow, RirBuilder::kAlways);
                    _b.bb = fast;
                    const Value faddr = compute_faddr();
                    _b.br(join);
                    _b.bb = slow;
                    const Value saddr = access(in.seg, offset(in), bytes, write, retry());
                    _b.br(join);
                    _b.bb = join;
                    const Value res = _b.f->newInst(::Op::Phi, IT_W, join);
                    addArg(res, faddr), addArg(res, saddr);
                    return _b.add(res);
                }
            }
        }
    }
    for (const AddrCache& c : _env.addrs) {
        if (c.addr && c.seg == in.seg && c.base == bv && c.index == iv && c.scale == in.scale && c.disp == disp && bytes <= c.bytes && (!write || c.write)) return c.addr;
    }
    const Value addr = access(in.seg, offset(in), bytes, write, retry());
    _env.addrs[_env.addr_next++ & (kAddrCache - 1u)] = {bv, iv, addr, disp, static_cast<uint8_t>(in.seg), in.scale, static_cast<uint8_t>(bytes), static_cast<uint8_t>(write)};
    return addr;
}

Lowering::Place Lowering::place(const Insn& in, uint32_t rmw_bytes) {
    if (in.mod == 3) return {false, in.rm, kDs, nullptr, nullptr};
    if (rmw_bytes)
        if (const Value addr = cached_addr(in, rmw_bytes, true)) return {true, 0, in.seg, nullptr, addr};
    return {true, 0, in.seg, offset(in), nullptr};
}

Value Lowering::stack(int32_t offset) {
    constexpr uint8_t kSp = 4;
    const Value sp = gpr(kSp);
    const Value off = _mode64 ? _b.c64(static_cast<uint64_t>(static_cast<int64_t>(offset))) : _b.c(static_cast<uint32_t>(offset));
    return _b.zext(offset ? _b.op(::Op::Add, sp, off) : sp, _shape.stack);
}

void Lowering::push(uint32_t bytes, Value v) {
    constexpr uint8_t kSp = 4;
    const Value sp = stack(-static_cast<int32_t>(bytes));
    store(kSs, sp, bytes, v);
    set_reg(kSp, _shape.stack, sp, true);
}

} // namespace vrtl
#endif
