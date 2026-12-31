// vrtl: x87 instructions on the x87 of an x86 host, where the registers of the guest stay between translated regions
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
//
// Generated code and the helpers it calls leave the host's x87 alone, all others find it empty: Jit::exec takes the state back.
// With 32 bits the helpers empty it (free_x87), and call() brings the registers back. Code with XMM registers, which may be rivr's
// own on the x87, is not in one region with x87 instructions.

#ifdef GPU_HAVE_RIVR_JIT
#include "hw/x86_cpuid.h"
#include "interp.h"
#include "jit.h"
#include "jit_lower.h"

namespace vrtl {

Value Lowering::x87_part(JitCalls::X87Part part) {
    return _b.call(helper(Helper::kX87), {_state, _b.c(static_cast<uint32_t>(part) << 16), _b.c(0), _b.c(0), _b.c(0)}, true);
}

Value Lowering::call(Helper h, std::initializer_list<Value> args, bool returns) {
    const Value v = _b.call(helper(h), args, returns);
    if (_fpu == Fpu::kHost && !_b.wide) {
        Block *const load = _b.block(), *const ready = _b.block();
        _b.br(kept(4, offsetof(JitState, x87_on_host)), ready, load);
        _b.bb = load;
        x87_part(JitCalls::X87Part::kToHost);
        _b.br(ready);
        _b.bb = ready;
    }
    return v;
}

#if defined(__x86_64__) || defined(__i386__)
uint64_t host_features(); // EDX and ECX of CPUID 1

namespace {
struct [[gnu::packed]] Image { // of FNSAVE
    uint32_t cw, sw, tw, pointers[4];
    struct [[gnu::packed]] {
        uint64_t sig;
        uint16_t se;
    } st[8];
};
static_assert(sizeof(Image) == 108);

// FCMOV, FUCOMI and FCOMI are of the Pentium Pro, FISTTP is of SSE3
bool host_has(uint32_t op, uint32_t r, bool memory) {
    if (memory) return r != 1 || !(op & 1u) || op == 0xD9 || (host_features() >> 32 & hw::cpuid::l1_ecx::kSse3) != 0;
    const bool later = r < 4 ? op == 0xDA || op == 0xDB : r < 7 && r != 4 && (op == 0xDB || op == 0xDF);
    return !later || (host_features() & hw::cpuid::l1_edx::kCmov) != 0;
}
} // namespace

void JitState::x87_to_host() {
    Image m{};
    m.cw = x87.cw | X87::kExcMask, m.sw = x87.sw, m.tw = x87.tw;
    for (uint32_t i = 0; i < 8; ++i) {
        const F80 v = x87.get(i);
        m.st[i] = {v.sig, v.se};
    }
    asm volatile("frstor %0" : : "m"(m));
    x87_on_host = 1;
}

void JitState::x87_from_host() {
    Image m;
    asm volatile("fnsave %0" : "=m"(m));
    x87_on_host = 0;
    x87.sw = static_cast<uint16_t>(m.sw), x87.wide = 0xFF;
    for (uint32_t i = 0; i < 8; ++i) x87.st[x87.phys(i)] = m.st[i].sig, x87.se[x87.phys(i)] = m.st[i].se;
    x87.set_tags(static_cast<uint16_t>(m.tw));
}

// Instructions of the host with the word in in RAX, and out what they leave in it
Value Lowering::host_code(std::initializer_list<uint8_t> bytes, Value in, bool out) {
    const Value i = _b.f->newInst(::Op::Asm, out ? IT_W : IT_VOID, _b.bb);
    i->imm = _calls.add_code(_calls.ctx, bytes.begin(), static_cast<uint32_t>(bytes.size()), in != nullptr, out);
    i->vol = true;
    if (in) addArg(i, in);
    return _b.add(i);
}

void Lowering::x87_to_host(uint64_t rip, bool retry) {
    const size_t on_host = offsetof(JitState, x87_on_host);
    Block *const load = _b.block(), *const loaded = _b.block(), *const ready = _b.block();
    _b.br(kept(4, on_host), ready, load);
    _b.bb = load;
    const Value ok = x87_part(JitCalls::X87Part::kToHost);
    Block* const miss = _b.block();
    _b.br(ok, loaded, miss, RirBuilder::kAlways);
    _b.bb = miss;
    if (retry) keep(4, offsetof(JitState, fpu_miss), _b.c(1));
    _b.br(leaving(rip_const(rip), retry));
    _b.bb = loaded;
    _b.br(ready);
    _b.bb = ready;
}

// The guest's instruction itself, with another address of its operand
bool Lowering::host_x87(const JitInsn& n) {
    const Insn& in = n.in;
    const uint32_t r = in.reg & 7u, rm = in.rm & 7u;
    if (!supports_x87(in) || !host_has(in.op, r, in.mod != 3)) return false;
    const uint8_t op = static_cast<uint8_t>(in.op), modrm = static_cast<uint8_t>(0xC0u | r << 3 | rm), at_rax = static_cast<uint8_t>(r << 3);
    const size_t cw_off = offsetof(JitState, x87) + offsetof(X87, cw);
    const Value low = _host_x87_slot;
    if (in.mod != 3) {
        if (op == 0xD9 && r == 5) { // FLDCW
            const Value ca = cached_addr(in, 2, false), cw = ca ? _b.load(2, ca) : load(in.seg, offset(in), 2);
            keep(2, cw_off, cw);
            _b.store(2, low, _b.op(::Op::Or, cw, _b.c(X87::kExcMask)));
            host_code({0xD9, 0x28}, low);
            Block* const masked = _b.block();
            _b.br(is(::Op::Eq, _b.op(::Op::And, _b.op(::Op::Not, cw), _b.c(X87::kReported)), _b.c(0)), masked, leaving(rip_const(n.rip + in.len), false), RirBuilder::kAlways);
            _b.bb = masked;
            return true;
        }
        const bool control = op == 0xD9 && r == 7, status = op == 0xDD && r == 7;
        if (control || status) {
            const Value v = control ? kept(2, cw_off) : _b.zext(host_code({0xDF, 0xE0}, nullptr, true), 2);
            if (const Value ca = cached_addr(in, 2, true)) invalidate_cw_mem(), _b.store(2, ca, v);
            else store(in.seg, offset(in), 2, v);
            return true;
        }
        const uint32_t loads = X87::loads(op, r), bytes = loads + X87::stores(op, r);
        if (const Value host = cached_addr(in, bytes, !loads)) {
            if (!loads) invalidate_cw_mem();
            host_code({op, at_rax}, host);
            return true;
        }
        const Value first = offset(in);
        const auto each_word = [&](auto part) { // part(offset in the guest's memory, address in the slot, bytes)
            for (uint32_t at = 0, n; at < bytes; at += n) {
                n = std::min(bytes - at, _b.wide ? 8u : 4u);
                part(!at ? first : _mode64 ? _b.at(first, at) : _b.sum(first, _b.c(at)), _b.at(low, at), n);
            }
        };
        if (loads) {
            each_word([&](Value from, Value to, uint32_t n) { _b.store(n, to, load(in.seg, from, n)); });
            host_code({op, at_rax}, low);
            return true;
        }
        // The register stays until the memory has the value.
        const bool pops = r != 2, plain = r == 3; // FST m32 for FSTP m32
        const Value whole = _b.at(low, 16);
        if (pops && !plain) host_code({0xDB, 0x38, 0xDB, 0x28}, whole); // FSTP and FLD m80
        host_code({op, static_cast<uint8_t>(plain ? 2u << 3 : at_rax)}, low);
        if (pops && !plain) host_code({0xDB, 0x28}, whole);
        each_word([&](Value to, Value from, uint32_t n) { store(in.seg, to, n, _b.load(n, from)); });
        if (pops) host_code({0xDD, 0xD8});
        return true;
    }
    if (op == 0xDF && r == 4) { // FNSTSW AX
        set_reg(0, 2, _b.zext(host_code({op, modrm}, nullptr, true), 2));
    } else if ((op == 0xDA || op == 0xDB) && r < 4) { // FCMOV
        static constexpr uint32_t kCc[4] = {0x2, 0x4, 0x6, 0xA};
        host_code({0x85, 0xC0, 0xDB, static_cast<uint8_t>(0xC8u | rm)}, condition(kCc[r] | (op & 1u))); // test eax, eax; fcmovne
    } else if ((op == 0xDB || op == 0xDF) && (r == 5 || r == 6)) { // FUCOMI, FCOMI and with a pop; setb al, setz ah, movzx eax, ax
        const Value v = host_code({op, modrm, 0x0F, 0x92, 0xC0, 0x0F, 0x94, 0xC4, 0x0F, 0xB7, 0xC0}, nullptr, true);
        const Value cf = _b.op(::Op::And, v, _b.c(1)), zf = _b.op(::Op::ShrL, v, _b.c(8)); // both and PF: not ordered
        const Value fl = _b.op(::Op::Or, _b.op(::Op::Or, cf, _b.op(::Op::Shl, _b.op(::Op::And, cf, zf), _b.c(2))), _b.op(::Op::Shl, zf, _b.c(6)));
        const size_t rf_off = offsetof(JitState, g) + offsetof(abi::x86::VmRegs, rflags);
        keep(4, rf_off, _b.op(::Op::Or, _b.op(::Op::And, kept(4, rf_off), _b.c(~0x8D5u)), fl));
        set_flags({});
    } else {
        if (op == 0xDB && modrm == 0xE3) keep(2, cw_off, _b.c(X87::kDefaultCw)); // FNINIT
        host_code({op, modrm});
    }
    return true;
}
#else
void JitState::x87_to_host() {}
void JitState::x87_from_host() {}
void Lowering::x87_to_host(uint64_t, bool) {}
Value Lowering::host_code(std::initializer_list<uint8_t>, Value, bool) { return nullptr; }
bool Lowering::host_x87(const JitInsn&) { return false; }
#endif

} // namespace vrtl
#endif
