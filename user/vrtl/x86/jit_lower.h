// vrtl: lowers a region of the guest's code to RIR
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "abi/endian.h"
#include "jit.h"
#include "rir_builder.h"
#include "vga.h"

#include <vector>

namespace vrtl {

struct Extended { // a number of Fpu::kExtended
    Value sig = nullptr, se = nullptr;
    Value from = nullptr;    // the bits in memory it was loaded from, integers with their sign extended
    uint8_t from_bytes = 0;  // of a float or double, plus kInteger of an integer
    static constexpr uint8_t kInteger = 0x10;
};

class Lowering {
public:
    static constexpr uint8_t kStrictWords = 1, kStrictFloats = 2; // accesses that the host has only at multiples of their size
    enum class Helper : uint8_t { kLoad, kStore, kCondition, kStep, kRepString, kSysFlow, kInvlpg, kPortOut, kPortIn, kRdtsc, kX87, kX87Number, kCount };
    struct Calls { // lazy external helper resolver + indirect tail-call signature + patchable direct exits
        uint32_t (*resolve)(void*, Helper) = nullptr;
        uint32_t (*add_patch_exit)(void*, uint64_t target_va, uint64_t target_rip) = nullptr;
        uint32_t (*add_code)(void*, const uint8_t* bytes, uint32_t n, bool in, bool out) = nullptr; // of the host, with a word in its first register
        void* ctx = nullptr;
        uint32_t chain_sig = 0;
    };
    Lowering(IRFunc* f, bool wide, const Region& region, const Calls& calls, bool fast_tier = false, Jit* jit = nullptr,
             bool has_mulhs = true, const CompileSink* sink = nullptr, uint8_t fround_modes = 0,
             bool cc_jit = false, bool has_v128 = false, bool has_vperm = false, bool has_carry = false, bool can_patch = false, bool use_traps = false, uint8_t strict = 0)
        : _b{f, nullptr, wide}, _region(region), _region_owner(sink && sink->region_owner ? sink->region_owner : &region), _shape(region.shape),
          _mode64(region.shape.mode == 8), _has_mulhs(has_mulhs), _cc_jit(cc_jit), _has_v128(has_v128 && !abi::is_big_endian()), _has_vperm(has_vperm), _has_carry(has_carry),
          _can_patch(can_patch), _use_traps(use_traps), _strict(strict), _fround_modes(fround_modes), _calls(calls), _jit(jit), _sink(sink), _fast_tier(fast_tier) {
        for (uint32_t& id : _helper_id) id = ~0u;
    }
    void run();

private:
    static constexpr uint32_t kGprs = 16;
    static constexpr uint8_t kCf = 1, kOther = 2, kAllFlags = 3;
    // Pinned guest GPRs passed in CC_JIT R8..R11 (args 4..7): RSP(4), RAX(0), RCX(1), RDX(2)
    static constexpr uint8_t kPinnedGprs[4] = {4, 0, 1, 2};
    static constexpr bool is_pinned_gpr(uint32_t r) { return r == 4 || r == 0 || r == 1 || r == 2; }
    bool is_paged() const { return _mode64 ? !(_shape.direct & 16u) : !(_shape.direct & 17u); }
    uint32_t gpr_count() const { return _mode64 ? 16u : 8u; }
    uint32_t gpr_bytes() const { return _mode64 ? 8u : 4u; }
    uint32_t rip_bytes() const { return _mode64 ? 8u : 4u; }
    uint32_t flag_bytes() const { return _b.wide ? 8u : 4u; }
    uint32_t flag_slot_bytes(uint32_t i) const { return i == 0 ? 4u : flag_bytes(); }
    uint16_t all_gprs() const { return _mode64 ? 0xFFFFu : 0x00FFu; }
    Value rip_const(uint64_t r) { return _mode64 ? _b.c64(r) : _b.c(static_cast<uint32_t>(r)); }

    struct Flags {
        FlagOp op = FlagOp::kNone; // none: they are as the state has them
        uint8_t size = 0;
        Value a = nullptr, b = nullptr, c = nullptr; // as in JitState
        Value r = nullptr;                           // the result
    };
    struct FlagSummary {
        static constexpr uint8_t kUninit = 0, kUnknown = 1, kSettled = 2, kKnown = 3;
        uint8_t kind = kUninit;
        FlagOp op = FlagOp::kNone;
        uint8_t size = 0;
        bool no_carry = false;
        bool operator==(const FlagSummary& o) const {
            return kind == o.kind && (kind != kKnown || (op == o.op && size == o.size && no_carry == o.no_carry));
        }
        bool operator!=(const FlagSummary& o) const { return !(*this == o); }
    };
    struct HoistedBase {
        uint8_t base_reg = 0;
        uint8_t seg = kDs;
        int32_t disp = 0;
        uint32_t span = 0; // max byte offset from base+disp
        Value host = nullptr; // verified host pointer to base+disp, or 0 if miss/cross-page
        bool write = false; // also verified writable & code-free
    };
    static constexpr uint32_t kMaxHoisted = 4;
    struct AddrCache {
        Value base = nullptr, index = nullptr, addr = nullptr;
        int64_t disp = 0;
        uint8_t seg = 0, scale = 0, bytes = 0, write = 0;
    };
    static constexpr uint32_t kAddrCache = 4;
    // Values of the registers that differ from the state or that code has read
    struct SelFlags {
        Value cond = nullptr;
        Flags t{}, n{};
        bool active = false;
    };
    struct Env {
        Value gpr[kGprs]{};
        uint16_t dirty = 0;
        Flags flags{};
        SelFlags sel_flags{};
        FlagSummary reach_flags{};
        bool flags_dirty = false;
        bool flags_settled = false;
        Value x87[8]{}, x87_se[8]{}, x87_from[8]{};
        uint8_t x87_from_bytes[8]{};
        uint8_t x87_dirty = 0;
        uint8_t x87_delta = 0;
        uint8_t x87_valid = 0;
        uint8_t x87_empty = 0;
        uint8_t x87_single = 0; // the values known to have 24 bits
        AddrCache addrs[kAddrCache]{};
        uint8_t addr_next = 0;
        uint8_t hoist_ok = 0;
        bool no_hoist = false;
        int8_t x87_rc_const = -1;
        Value cw_mem_addr = nullptr;
        Value cw_mem_base = nullptr;
        int64_t cw_mem_disp = 0;
        uint8_t cw_mem_seg = 0xFFu;
        int8_t cw_mem_rc = -1;
    };
    struct Place { // of an operand
        bool memory;
        uint8_t reg;
        Seg seg;
        Value offset;
        Value addr = nullptr;
    };
    struct Todo {
        uint32_t block;
        Env env;
    };

    // State
    static constexpr size_t kXmm = offsetof(JitState, sse) + offsetof(JitState::Sse, xmm);
    // Where the low bytes of a field are, which a big-endian host has at its end. The guest's registers have 64 bits.
    static constexpr size_t field(size_t offset, uint32_t bytes) {
        if (!abi::is_big_endian()) return offset;
        constexpr size_t kSegs = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, cs), kCr2 = offsetof(JitState, cr2);
        const bool wide = offset < kSegs || (offset < kCr2 ? (offset - kSegs & offsetof(abi::x86::VmSeg, base)) != 0
                                                           : offset < kCr2 + 16u || offset - kXmm < sizeof(JitState::Sse::xmm));
        return offset ^ ((wide ? 8u : offset == offsetof(JitState, io_val) ? 4u : bytes) - bytes);
    }
    Value state_at(size_t offset, uint32_t bytes) { return _b.at(_state, static_cast<uint32_t>(field(offset, bytes))); }
    void keep(uint32_t bytes, size_t offset, Value v) { _b.store(bytes, state_at(offset, bytes), v); }
    void keep_region() { keep(sizeof(uintptr_t), offsetof(JitState, region), _b.word(reinterpret_cast<intptr_t>(_region_owner))); }
    Value kept(uint32_t bytes, size_t offset) { return _b.load(bytes, state_at(offset, bytes)); }
    bool has_fround(FRoundMode m) const { return (_fround_modes >> m & 1u) != 0; }
    bool is_const_direct32_ram(uint32_t cva, uint32_t bytes) const {
        if (_shape.mode != 4 || (_shape.direct & 3u) != 3u) return false;
        const uint64_t end = uint64_t{cva} + bytes;
        if (_region.high_end > 0x100000u && cva >= 0x100000u && end <= uint64_t{_region.high_end} + 3u) return true;
        return _region.direct_end && end <= std::min(uint64_t{_region.direct_end} + 3u, uint64_t{Vga::kWindow}); // what is behind changes with the video mode
    }
    uint32_t helper(Helper h) {
        uint32_t& id = _helper_id[static_cast<size_t>(h)];
        if (id == ~0u) id = _calls.resolve(_calls.ctx, h);
        return id;
    }
    Value load_gpr_slot(uint32_t i);
    void store_gpr_slot(uint32_t i, Value v);
    Value load_flag_slot(uint32_t i);
    void store_flag_slot(uint32_t i, Value v);
    Value load_budget() { return _budget_slot ? _b.load(4, _budget_slot) : kept(4, offsetof(JitState, budget)); }
    void store_budget(Value v) { _budget_slot ? _b.store(4, _budget_slot, v) : keep(4, offsetof(JitState, budget), v); }
    Value pinned_gpr_val(uint32_t r, bool use_env);
    void spill_pinned(const Value pin_v[4]);
    void emit_tail_chain(Value fn, Value rem, const Value pin_v[4] = nullptr);
    void flush(bool keep_flags = true);
    void flush_flags();
    void flush_x87();
    void sync_flags(); // flush_flags + copy flag slots to JitState (for vrtl_condition / exit / step)
    void sync_state(bool sync_budget = true, bool sync_pinned = true); // flush + copy GPR, budget, and flag slots to JitState
    void sync_slots_to_state(bool sync_budget = true, bool sync_pinned = true); // copy GPR, budget, x87, and flag slots to JitState
    void invalidate_cw_mem() { _env.cw_mem_addr = nullptr, _env.cw_mem_base = nullptr, _env.cw_mem_seg = 0xFFu, _env.cw_mem_rc = -1; }
    // Additional V128 helpers (on top of RirBuilder)
    Value vsplat(u8 ty, Value scalar) { return _b.add(_b.f->newInst(::Op::VSplat, ty, _b.bb, IRFunc::zeroLoc, scalar)); }
    Value vmask(Value vec) { return _b.add(_b.f->newInst(::Op::VMask, IT_W, _b.bb, IRFunc::zeroLoc, vec)); }
    Value vzip(u8 ty, Value a, Value b, int64_t imm) {
        const Value i = _b.f->newInst(::Op::VZip, ty, _b.bb, IRFunc::zeroLoc, a, b);
        i->imm = imm;
        return _b.add(i);
    }
    Value vperm(u8 ty, Value a, Value ctl) { return _b.add(_b.f->newInst(::Op::VPerm, ty, _b.bb, IRFunc::zeroLoc, a, ctl)); }
    Value vextract(Value vec, uint32_t lane, uint32_t bytes) {
        const Value i = _b.f->newInst(::Op::VExtract, IT_W, _b.bb, IRFunc::zeroLoc, vec);
        i->size = static_cast<u8>(bytes);
        i->imm = lane;
        return _b.add(i);
    }
    Value vswap(u8 ty, Value vec) { return _b.add(_b.f->newInst(::Op::VSwap, ty, _b.bb, IRFunc::zeroLoc, vec)); }
    Value vitof(u8 ty, Value vec) {
        const Value i = _b.f->newInst(::Op::IToF, ty, _b.bb, IRFunc::zeroLoc, vec);
        i->sign = true;
        return _b.add(i);
    }
    Value vftoi(u8 ty, Value vec) {
        const Value i = _b.f->newInst(::Op::FToI, ty, _b.bb, IRFunc::zeroLoc, vec);
        i->sign = true;
        return _b.add(i);
    }
    Block* leaving(Value rip, bool retry, uint32_t chain_cost = 0); // a block that returns or chains from here
    Block* retry();
    Block* shared_retry();
#if defined(__x86_64__) // (i386's may be the x87, which prefers the larger of two)
    static constexpr bool kHostNans = true;
#else
    static constexpr bool kHostNans = false;
#endif
    Value number(Value r) { return _b.fcmp(::Op::FEq, r, r); }
    void unless_nan(Value numbers); // SSE code goes on with these results, the interpreter makes x86's NaNs on other hosts
    Block* shared_chain();
    Value gpr(uint32_t n);
    Value reg(uint32_t n, uint32_t bytes, bool rex = false);
    void set_reg(uint32_t n, uint32_t bytes, Value v, bool rex = false);

    // Memory (jit_memory.cc); it comes first in each instruction, which can be left there.
    Value access(Seg seg, Value offset, uint32_t bytes, bool write, Block* slow); // the host's address
    Value in_ranges(Value va, uint32_t bytes, bool write, Block* slow);
    Value in_pages(Value va, uint32_t bytes, bool write, Block* slow);
    Value swapped(Value v, uint32_t bytes) { return abi::is_big_endian() && bytes > 1 ? _b.op(::Op::Bswap, v, int64_t{bytes} * 8) : v; }
    // Accesses of the guest's memory at an address of access(), which may be any
    template <typename Emit> Value at_any(uint32_t bytes, Value at, bool strict, Emit emit);
    Value guest_load(uint32_t bytes, Value at);
    void guest_store(uint32_t bytes, Value at, Value v);
    Value guest_fload(uint32_t bytes, Value at);
    void guest_fstore(uint32_t bytes, Value at, Value v);
    Value seg_base(Seg seg);
    Value seg_relative(Seg seg, Value offset);
    void set_real_seg(uint32_t seg, Value sel);
    Value load(Seg seg, Value offset, uint32_t bytes);
    void store(Seg seg, Value offset, uint32_t bytes, Value v);
    Value load_f64(Seg seg, Value offset);
    void store_f64(Seg seg, Value offset, Value v);
    Value offset(const Insn& in);
    Place place(const Insn& in, uint32_t rmw_bytes = 0);
    Value cached_addr(const Insn& in, uint32_t bytes, bool write);
    Value get(const Place& p, uint32_t bytes, bool rex = false) { return p.memory ? (p.addr ? guest_load(bytes, p.addr) : load(p.seg, p.offset, bytes)) : reg(p.reg, bytes, rex); }
    void put(const Place& p, uint32_t bytes, Value v, bool rex = false) {
        if (p.memory) {
            invalidate_cw_mem();
            p.addr ? guest_store(bytes, p.addr, v) : store(p.seg, p.offset, bytes, v);
        } else {
            set_reg(p.reg, bytes, v, rex);
        }
    }
    Value stack(int32_t offset);
    void push(uint32_t bytes, Value v);

    // Flags (jit_flags.cc)
    void set_flags(const Flags& flags) {
        if (flags.op == FlagOp::kNone && _env.flags_settled && !_env.flags_dirty && !_env.sel_flags.active) return;
        _env.sel_flags = {};
        _env.flags = flags;
        _env.reach_flags = {};
        _env.flags_dirty = true;
        _env.flags_settled = flags.op == FlagOp::kNone;
    }
    void materialize_reach_flags();
    void settle_rflags();
    Value top(Value v, uint32_t bytes) { return _b.op(::Op::And, _b.op(::Op::ShrL, v, _b.c(bytes * 8u - 1u)), _b.c(1)); }
    Value is(::Op o, Value a, Value b) { return _b.op(o, a, b); }
    Value carry();
    Value overflow();
    Value condition(uint32_t cc);

    // Instructions
    Value immediate(const JitInsn& n, uint32_t bytes);
    Value patched(const int64_t& field) { // of an instruction, for the registers' size
        return _b.load(gpr_bytes(), _b.word(reinterpret_cast<intptr_t>(&field) + (abi::is_big_endian() ? 8 - static_cast<intptr_t>(gpr_bytes()) : 0)));
    }
    Value arithmetic(uint32_t which, Value a, Value b, uint32_t bytes, Flags& flags, bool live_flags = true);
    Value count(Value a, uint32_t bytes, bool down, Flags& flags, bool live_cf);
    void shift(uint32_t which, const Place& p, uint32_t bytes, uint32_t n, uint8_t live_flags, bool rex = false);
    void shift_double(const Insn& in, uint8_t live_flags);
    Value mulhs(Value a, Value b);
    void multiply(Value a, Value b, bool sign, Value& low, Value& high);
    void multiply_low(const Insn& in, Value a, Value b, uint8_t live_flags);
    void analyze();
    bool plain(const JitInsn& n, uint8_t live_flags); // false if the interpreter has to do it
    bool plain_0f(const JitInsn& n, uint8_t live_flags);
    bool plain_x87(const JitInsn& n);
    bool plain_sse(const JitInsn& n);
    bool supports_x87(const Insn& in) const;
    bool inlines_x87(const Insn& in) const;
    static bool rounds_x87(const Insn& in) { // by the control word, with a result that is no integer
        const uint32_t op = in.op, r = in.reg & 7u;
        if (op == 0xD9) return in.mod != 3 ? r == 2 || r == 3 : r == 7 && (in.rm & 7u) == 2;
        return op != 0xDB && op != 0xDD && op != 0xDF && r != 2 && r != 3 && !(op == 0xDA && in.mod == 3);
    }
    void call_x87(const JitInsn& n);
    bool extended_x87(const JitInsn& n);
    Extended extended_get(uint32_t i);
    void extended_set(uint32_t i, Extended v);
    void extended_push(Extended v);
    Extended extended_call(uint32_t code, Extended a, Extended b = {});
    Extended extended_phi(Extended a, Extended b);
    template <class F>
    Extended extended_or_call(Value k, uint32_t code, Extended a, Extended b, F usual);
    Extended extended_round(Value hi, Value lo, Value e, Value sign);
    Extended extended_arithmetic(uint32_t kind, Extended a, Extended b);
    Extended extended_from(Value bits, uint32_t precision, uint32_t exp_bits);
    Extended extended_from_int(Value v);
    Value extended_to(Extended v, uint32_t precision, uint32_t exp_bits);
    Value extended_copy(Extended v, uint32_t bytes, bool integer);
    bool host_x87(const JitInsn& n);
    void x87_to_host(uint64_t rip, bool retry);
    Value x87_part(JitCalls::X87Part part);
    Value call(Helper h, std::initializer_list<Value> args, bool returns);
    Value host_code(std::initializer_list<uint8_t> bytes, Value in = nullptr, bool out = false);
    Value x87_fits(bool nearest);
    Value x87_extended(bool nearest);
    void check_x87(uint64_t next);
    void x87_only_if(Value k);
    Value x87_error(size_t field, uint32_t more = 0);
    void x87_no_error(size_t field = offsetof(X87, sw));
    void x87_nearest();
    Value half_of(Value v, bool high);
    Value f64_of(Value lo, Value hi);
    Value x87_quiet(Value v);
    Value x87_to_single(Value v, uint32_t kind = 0, Value a = nullptr, Value b = nullptr);
    void x87_in_range(Value k, Value r, uint32_t kind, Value a, Value b); // or an exact zero
    Value x87_arith(uint32_t kind, Value a, Value b, bool single);
    Value x87_sqrt(Value v, bool single);
    void x87_ordered(Value a, Value b);
    bool supports_sse(const Insn& in) const;
    void sync_x87_top();
    Value x87_slot(Value idx);
    Value x87_se_slot(Value idx);
    Value x87_get(uint32_t i);
    void x87_set(uint32_t i, Value v, bool single = false);
    void x87_push(Value v, bool single = false);
    void x87_pop();
    void x87_cmp(Value a, Value b);
    Value fselect(Value cond, Value tval, Value fval);
    Value x87_round(Value v, bool for_ftoi, uint32_t int_bytes = 8);
    void step(const JitInsn& n);

    // Control flow
    void block(uint32_t i);
    void end(const JitBlock& b, const JitInsn& n);
    bool try_fold_branch(Value k, bool flip, const JitBlock& b, uint64_t from_rip, uint32_t cost);
    bool joins(int32_t block) const {
        if (block < 0) return false;
        const uint32_t idx = static_cast<uint32_t>(block);
        if (idx < _folded_join.size() && _folded_join[idx]) return false;
        return _region.blocks[idx].edges > 1 || (block == 0 && _self_reentry);
    }
    Block* edge_bb(int32_t to, uint64_t rip, uint32_t cost, uint64_t from_rip);
    void emit_branch(Value k, bool flip, const JitBlock& b, uint64_t from_rip, uint32_t cost);
    void leave(Value rip, uint32_t chain_cost, bool is_ret = false);
    void leave_to(Value rip); // that is checked against the limit
    Value checked(Value rip, uint32_t bytes);
    Block* target(int32_t block, uint64_t rip, uint32_t chain_cost);

    bool can_link() const { return (_sink && _sink->alloc_link) || _jit != nullptr; }
    bool can_ic() const { return (_sink && _sink->alloc_ic) || _jit != nullptr; }
    void (**alloc_link(uint64_t va))(JitState*) { return (_sink && _sink->alloc_link) ? _sink->alloc_link(_sink->ctx, va) : _jit->alloc_link(va); }
    Jit::IcSlot* alloc_ic() { return (_sink && _sink->alloc_ic) ? _sink->alloc_ic(_sink->ctx) : _jit->alloc_ic(); }

    RirBuilder _b;
    const Region& _region;
    const Region* _region_owner;
    const JitShape _shape;
    const bool _mode64, _has_mulhs, _cc_jit, _has_v128, _has_vperm, _has_carry, _can_patch, _use_traps;
    const uint8_t _strict;
    const uint8_t _fround_modes;
    const Calls _calls;
    uint32_t _helper_id[static_cast<size_t>(Helper::kCount)]{};
    Jit* _jit = nullptr;
    const CompileSink* _sink = nullptr;
    const JitInsn* _insn = nullptr;
    Value _state = nullptr, _arg_base = nullptr, _arg_aux = nullptr, _arg_budget = nullptr;
    Value _arg_gpr[kGprs]{};
    Value _gpr_slot[kGprs]{};
    Value _xmm_slot[kGprs]{};
    Value _budget_slot = nullptr, _x87_top_slot = nullptr, _x87_tmp_slot = nullptr, _x87_rc = nullptr;
    Value _host_x87_slot = nullptr; // for operands of 10 bytes, two
    Fpu _fpu = Fpu::kAny;
    Value _flag_slot[4]{};
    Value _direct_ram = nullptr, _arena_size = nullptr, _arena_end4 = nullptr, _direct_end = nullptr, _high_end = nullptr, _high_span = nullptr, _page_map = nullptr, _vga_direct = nullptr, _vga_base = nullptr, _vga_all_planes = nullptr, _vga_limit[3]{}, _lines_base = nullptr;
    Value _seg_first[6]{}, _seg_base[6]{}, _seg_load_end[6]{}, _seg_store_end[6]{};
    uint16_t _used_gprs = 0xFFFF, _written_gprs = 0xFFFF, _xmm_slots_mask = 0, _xmm_slots_written = 0, _xmm_ss_mask = 0, _xmm_ss_written = 0, _xmm_v128_mask = 0, _xmm_v128_written = 0;
    uint8_t _seg_written = 0, _used_segs = 0x3Fu, _spilled_unused_pin = 0;
    bool _uses_mem = true, _writes_mem = true, _uses_flags = true, _writes_flags = true, _uses_x87 = false, _writes_x87_cw = false, _uses_x87_round = false, _x87_nearest = false, _has_loop = false, _pure_leaf = false, _fast_tier = false, _hoisted_invariant = false, _self_reentry = false;
    HoistedBase _hoisted[kMaxHoisted]{};
    uint32_t _num_hoisted = 0;
    Block *_retry_bb = nullptr, *_chain_bb = nullptr, *_reentry_bb = nullptr;
    std::vector<uint8_t> _live_flags{}, _block_in_live{}, _block_in_live_normal{}, _folded_join{};
    std::vector<FlagSummary> _block_in_flag{};
    Env _env{};
    std::vector<Block*> _blocks{};
    std::vector<Todo> _todo{};
};

} // namespace vrtl
