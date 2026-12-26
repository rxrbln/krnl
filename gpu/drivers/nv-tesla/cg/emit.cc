// G80 code emission: register / branch target fixups, relocation list and the compiler entry point
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-tesla/cg/lir.h"

namespace fb::nvt {

namespace cg {

namespace {

enum Act : uint8_t { kKeep, kDrop, kExitFlag, kJoinFlag };

// Long ALU forms without immediate, predicated too (Mesa trySetExitModifier: the exit applies to all lanes); no
// texture, interpolation, SFU or memory loads, whose results arrive late
bool exit_capable(const LInst& in) {
    const uint32_t l = g80::lo(in.bits), h = g80::hi(in.bits);
    if (in.kind != Kind::kNormal || (l & 3) != 1 || (h & 3) != 0) return false;
    switch (l >> 28) {
    case 0x0: return (h & 0xffc00000u) == 0x80c00000u; // st o[]
    case 0x1: return in.bits == g80::mov(0, 0) || in.bits == g80::mov(0, g80::kRZ); // Mesa: exit mov b32 $r3 $r63
    case 0x2: case 0x3: case 0xa: case 0xb: case 0xe: return true;
    case 0xc: return !(h & 0x80000000u); // fmul, not quadop
    case 0xd: return (h & 0xe0000000u) == 0; // logic
    default: return false;
    }
}

} // namespace

const char* encode(const Lir& L, const Vec<uint8_t>& phys, Vec<uint32_t>& out, Vec<G80Reloc>& relocs, uint32_t& insns) {
    // Moves the allocator turned into register identities are dropped
    auto reg_of = [&](const Ref& r) { return r.v == kNoV ? 2u * g80::kRZ : 2u * (phys[r.v] + r.sub) + (r.half ? r.half - 1u : 0); };
    Vec<uint8_t> act; // per instruction: kKeep, kDrop, kExitFlag or kJoinFlag
    if (!act.resize(L.code.size())) return "out of memory";
    auto identity = [&](const LInst& in) {
        return in.kind == Kind::kNormal && in.bits == g80::mov(0, 0) && !in.slot[0].half && !in.slot[1].half &&
               reg_of(in.slot[0]) == reg_of(in.slot[1]);
    };
    for (size_t i = 0; i < L.code.size(); ++i) act[i] = identity(L.code[i]) ? kDrop : kKeep;
    auto is_join = [&](size_t i) { return L.code[i].kind == Kind::kNormal && L.code[i].bits == g80::set_join(g80::nop()); };
    auto is_exit = [&](size_t i) { return L.code[i].kind == Kind::kExit && L.code[i].bits == g80::set_exit(g80::nop()); };
    // Labels at the join hold the values quad lanes read until the end of the IF
    auto quad_kept = [&](size_t i) {
        bool kept = false;
        for (size_t k = i; k-- > 0 && L.code[k].kind == Kind::kLabel;) kept |= L.code[k].imp_n != 0;
        return kept;
    };
    // Paths that meet only to exit need no rejoin: each exits on its own, as after a return in one arm
    Vec<uint32_t> joinat_of; // label -> joinat instruction + 1
    if (!joinat_of.resize(L.labels)) return "out of memory";
    for (uint32_t& x : joinat_of) x = 0;
    for (size_t i = 0; i < L.code.size(); ++i)
        if (L.code[i].kind == Kind::kJoinAt) joinat_of[L.code[i].target] = static_cast<uint32_t>(i + 1);
    for (size_t i = L.code.size(); i-- > 0;) {
        if (act[i] == kDrop || !is_join(i)) continue;
        size_t j = i + 1;
        while (j < L.code.size() && (act[j] == kDrop || L.code[j].kind == Kind::kLabel)) ++j;
        if (j == L.code.size() || !is_exit(j) || quad_kept(i)) continue;
        bool found = false;
        for (size_t k = i; k-- > 0 && L.code[k].kind == Kind::kLabel;)
            if (const uint32_t ja = joinat_of[L.code[k].target]) act[ja - 1] = kDrop, found = true;
        if (found) act[i] = kDrop;
    }
    for (size_t i = 0; i < L.code.size(); ++i) {
        const LInst& in = L.code[i];
        if (in.kind != Kind::kExit || in.bits != g80::set_exit(g80::nop())) continue;
        // the exit flag joins the instruction before, in the same block (Mesa replaceExitWithModifier)
        size_t j = i;
        while (j > 0 && act[j - 1] == kDrop) --j;
        if (j > 0 && exit_capable(L.code[j - 1])) act[j - 1] = kExitFlag, act[i] = kDrop;
    }
    // A join nop goes onto the next instruction at the same address (Mesa FlatteningPass::visit, hasJoin); the first
    // path may run it before the rejoin, so not where quad-read values must stay intact
    for (size_t i = 0; i < L.code.size(); ++i) {
        if (act[i] == kDrop || !is_join(i) || quad_kept(i)) continue;
        size_t j = i + 1;
        while (j < L.code.size() && act[j] == kDrop && L.code[j].kind != Kind::kLabel) ++j;
        if (j < L.code.size() && act[j] == kKeep && exit_capable(L.code[j]) && !L.code[j].predicated())
            act[j] = kJoinFlag, act[i] = kDrop;
    }
    Vec<uint32_t> addr;
    if (!addr.resize(L.labels)) return "out of memory";
    uint32_t pc = 0;
    for (size_t i = 0; i < L.code.size(); ++i) {
        if (L.code[i].kind == Kind::kLabel) addr[L.code[i].target] = pc;
        else if (act[i] != kDrop) pc += 8;
    }
    if (pc > 0x1000000) return "program exceeds the 16 MiB code space";
    insns = pc / 8;
    for (size_t i = 0; i < L.code.size(); ++i) {
        const LInst& in = L.code[i];
        if (in.kind == Kind::kLabel || act[i] == kDrop) continue;
        Insn w = act[i] == kExitFlag ? g80::set_exit(in.bits) : act[i] == kJoinFlag ? g80::set_join(in.bits) : in.bits;
        for (unsigned s = 0; s < kSlots; ++s) {
            const Ref r = in.slot[s];
            if (r.v == kNoV) continue;
            const uint32_t p = phys[r.v] + r.sub;
            if (p >= g80::kMaxGpr) return "internal: register out of range";
            w |= Insn{r.half ? 2 * p + (r.half - 1u) : p} << kSlotPos[s];
        }
        // Absolute code addresses from the program start, relocated by the upload offset
        if (in.kind == Kind::kBra || in.kind == Kind::kJoinAt || in.kind == Kind::kPreBrk) {
            w = g80::with_target(w, addr[in.target]);
            if (!relocs.push(G80Reloc{static_cast<uint32_t>(out.size())})) return "out of memory";
        }
        if (!out.push(g80::lo(w)) || !out.push(g80::hi(w))) return "out of memory";
    }
    return nullptr;
}

} // namespace cg

bool g80_compile(const gpu::shader::Module& m, const G80Options& o, G80Program& p, const char** err) {
    auto fail = [&](const char* e) {
        if (err) *err = e;
        return false;
    };
    // G80 has no GS instancing: the invocations run in a loop
    gpu::shader::Module looped;
    const bool loop = m.stage == gpu::shader::Stage::kGeometry && m.gs_invocations > 1;
    const char* e = loop ? gpu::shader::lower_gs_invocations(m, looped) : nullptr;
    // FP results merged into their precolored registers and texture tuples read in place of their copies cannot
    // spill: without both again if allocation fails
    for (int pass = 0; pass < 2 && !e; ++pass) {
        p = G80Program{};
        cg::Lir L;
        cg::Vec<uint8_t> phys;
        e = cg::select(loop ? looped : m, o, L, p);
        if (!e) e = cg::zero_copies(L);
        if (!e) e = cg::drop_dead(L);
        if (!e && pass == 0) e = cg::hoist_consts(L); // longer live ranges: not when allocation failed
        if (!e) e = cg::vector_stores(L);
        if (!e) e = cg::vector_loads(L);
        if (!e) e = cg::tuple_moves(L, pass == 0);
        if (!e) e = cg::if_convert(L);
        if (!e) e = cg::fuse_conditions(L);
        if (!e) e = cg::same_consts(L);
        if (!e) e = cg::coalesce(L, pass == 0);
        if (!e) e = cg::same_moves(L);
        if (!e && !pass && m.stage == gpu::shader::Stage::kFragment) cg::early_tex(L);
        if (!e && m.stage == gpu::shader::Stage::kVertex) e = cg::fuse_outputs(L);
        if (!e) {
            e = cg::allocate(L, o.max_gprs, phys, p.alloc_temp, p.spills);
            if (e && pass == 0) {
                e = nullptr;
                continue;
            }
        }
        if (!e) {
            p.local_bytes = (L.local_bytes + 15) & ~15u;
            if (p.local_bytes > o.max_local_bytes) e = "local memory (temp arrays and spills) exceeds max_local_bytes";
        }
        if (!e) e = cg::encode(L, phys, p.code, p.relocs, p.insns);
        break;
    }
    if (!e && m.stage == gpu::shader::Stage::kFragment && p.alloc_temp < p.result_count) p.alloc_temp = p.result_count;
    if (e) {
        p.code.clear();
        p.relocs.clear();
        return fail(e);
    }
    if (err) *err = nullptr;
    return true;
}

void g80_relocate(uint32_t* code, const G80Reloc* relocs, uint32_t n, uint32_t base) {
    for (uint32_t i = 0; i < n; ++i) {
        uint32_t* w = code + relocs[i].word;
        const uint32_t a = g80::target_of(w[0], w[1]) + base;
        const g80::Insn x = g80::with_target(g80::W(w[0], w[1]), a);
        w[0] = g80::lo(x), w[1] = g80::hi(x);
    }
}

} // namespace fb::nvt
