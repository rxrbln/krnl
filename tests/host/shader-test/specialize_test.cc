// Constant fragment branches compared with execution of the unspecialized IR
// Copyright (C) 2027 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
#include "core/shader/specialize.h"
#include "core/shader/interp.h"
#include <cassert>
#include <cstdio>
#include <cstring>

using namespace gpu::shader;

// A flat field guards a uniform-bounded loop. The initial step flag
// prevents a continue from skipping the increment on later iterations.
static void build(Module& m) {
    m.stage = Stage::kFragment;
    const auto flags = m.input(Sem::kGeneric, 5, Interp::kFlat);
    const auto value = m.input(Sem::kGeneric, 2);
    const auto extra = m.input(Sem::kGeneric, 3);
    const auto color = m.output(Sem::kColor);
    m.cbuf(2, 2);
    const auto a = m.temp(), b = m.temp(), c = m.temp();
    const auto imm = m.imm_u(0, 1, ~0u, 0);
    m.emit(Op::kMov, odst(color), isrc(value));
    m.emit(Op::kIEq, rdst(a, 1), isrc(flags, swz_rep(2)), msrc(imm));
    m.emit(Op::kNot, rdst(b, 1), rsrc(a));
    m.emit(Op::kIf, {}, rsrc(b));
    m.emit(Op::kMov, rdst(b, 1), msrc(imm));
    m.emit(Op::kMov, rdst(a, 1), msrc(imm, swz_rep(2)));
    m.emit(Op::kLoop);
    m.emit(Op::kIf, {}, rsrc(a));
    m.emit(Op::kElse);
    m.emit(Op::kIAdd, rdst(b, 1), rsrc(b), msrc(imm, swz_rep(1)));
    m.emit(Op::kEndIf);
    m.emit(Op::kMov, rdst(a, 1), msrc(imm));
    m.emit(Op::kULt, rdst(c, 1), rsrc(b), csrc(2, 1, swz_rep(3)));
    m.emit(Op::kIf, {}, rsrc(c));
    m.emit(Op::kElse);
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    m.emit(Op::kMov, odst(color), isrc(extra));
    m.emit(Op::kCont);
    m.emit(Op::kEndLoop);
    m.emit(Op::kEndIf);
    assert(validate(m));
}

static interp::Reg run(const Module& m, uint32_t flags, uint32_t count) {
    auto* program = interp::create(m);
    interp::Machine machine;
    assert(program && machine.bind(program));
    const uint32_t uniform[8] = {8, 7, 6, 5, 4, 3, 2, count};
    machine.set_cbuf(2, reinterpret_cast<const uint8_t*>(uniform), sizeof(uniform));
    for (unsigned i = 0; i < m.inputs.size(); ++i) {
        for (unsigned c = 0; c < 4; ++c)
            for (unsigned lane = 0; lane < 4; ++lane)
                machine.in(i)->v[c][lane] = m.inputs[i].index == 5 && c == 2 ? flags :
                    0x3f000000u + 100 * m.inputs[i].index + 4 * c + lane;
    }
    assert(machine.run(15, true) == 15);
    const auto result = *machine.out(0);
    interp::destroy(program);
    return result;
}

int main() {
    Module m, out;
    build(m);
    unsigned specialized = 0;
    for (unsigned state = 0; state < 16; ++state) {
        const unsigned flags = state & 1, count = state & 2;
        const bool know_flags = state & 4, know_count = state & 8;
        auto read = [&](const Src& s, unsigned lane, uint32_t& bits) {
            if (s.file == File::kInput) {
                assert(s.index == 0 && lane == 2);
                bits = flags;
                return know_flags;
            }
            assert(s.file == File::kConst && s.buf == 2 && s.index == 1 && lane == 3);
            bits = count;
            return know_count;
        };
        const bool ok = specialize_fragment(m, out, read);
        assert(ok == ((know_flags && !flags) || (know_count && (!count || know_flags))));
        if (!ok) continue;
        assert(validate(out) && out.inputs[0].index == 2);
        if (flags && count) assert(out.code.size() == 3 && out.inputs.size() == 2);
        else assert(out.code.size() == 1 && out.inputs.size() == 1);
        auto before = run(m, flags, count), after = run(out, flags, count);
        assert(!memcmp(&before, &after, sizeof(before)));
        ++specialized;
    }
    auto eight = [](const Src&, unsigned, uint32_t& bits) { bits = 8; return true; };
    assert(specialize_fragment(m, out, eight) && validate(out));
    auto original_loop = run(m, 8, 8), expanded_loop = run(out, 8, 8);
    assert(!memcmp(&original_loop, &expanded_loop, sizeof(original_loop)));
    ++specialized;
    // More than eight back edges, an unproven loop exit, or a relative
    // access beyond the declaration must leave the shader untouched.
    auto active = [](const Src&, unsigned, uint32_t& bits) { bits = 9; return true; };
    assert(!specialize_fragment(m, out, active));
    auto one = [](const Src&, unsigned, uint32_t& bits) { bits = 1; return true; };
    auto& body = m.code[17];
    assert(body.op == Op::kMov);
    const auto original = body.src[0];
    auto offset = csrc(2, 1);
    offset.rel = 1;
    body.src[0] = offset;
    assert(validate(m) && specialize_fragment(m, out, one));
    assert(out.code.back().src[0].rel == kNoRel && out.code.back().src[0].index == 1);
    auto two = [](const Src&, unsigned, uint32_t& bits) { bits = 2; return true; };
    assert(!specialize_fragment(m, out, two));
    body.src[0] = original;
    auto unknown = [](const Src&, unsigned, uint32_t&) { return false; };
    // Conditional side effects cannot disappear even if the loop exits.
    m.code[11] = {};
    m.code[11].op = Op::kKill;
    assert(validate(m));
    assert(!specialize_fragment(m, out, [](const Src& s, unsigned, uint32_t& bits) {
        bits = 0;
        return s.file == File::kConst;
    }));

    // Preserve a live, unrelated lane when removing a predicate in the
    // same temp. Take both sides over consecutive uses of the scratch IR.
    Module choice;
    choice.stage = Stage::kFragment;
    const auto input = choice.input(Sem::kGeneric, 2);
    const auto mask = choice.input(Sem::kGeneric, 5, Interp::kFlat);
    const auto color = choice.output(Sem::kColor);
    const auto t = choice.temp();
    choice.emit(Op::kMov, rdst(t, 2), isrc(input));
    choice.emit(Op::kMov, rdst(t, 1), isrc(mask, swz_rep(2)));
    choice.emit(Op::kIf, {}, rsrc(t));
    choice.emit(Op::kMov, odst(color), rsrc(t, swz_rep(1)));
    choice.emit(Op::kElse);
    choice.emit(Op::kMov, odst(color), isrc(input));
    choice.emit(Op::kEndIf);
    assert(validate(choice) && !specialize_fragment(choice, out, unknown));
    for (unsigned flag = 0; flag < 2; ++flag) {
        auto read = [&](const Src& src, unsigned component, uint32_t& bits) {
            assert(src.file == File::kInput && src.index == mask && component == 2);
            bits = flag;
            return true;
        };
        assert(specialize_fragment(choice, out, read) && validate(out));
        assert(out.code.size() == 1 + flag && out.temps == flag);
        const auto before = run(choice, flag, 0), after = run(out, flag, 0);
        assert(!memcmp(&before, &after, sizeof(before)));
        ++specialized;
    }
    choice.inputs[mask].interp = Interp::kSmooth;
    assert(!specialize_fragment(choice, out, [](const Src&, unsigned, uint32_t&) {
        assert(false); // never request draw-wide constants for smooth inputs
        return false;
    }));

    Module vs;
    const auto attr = vs.input(Sem::kGeneric, 3);
    const auto vary = vs.output(Sem::kGeneric, 5);
    vs.emit(Op::kMov, odst(vary, 4), isrc(attr, swz_rep(1)));
    unsigned loc, lane;
    assert(flat_attribute(vs, m.inputs[0], 2, loc, lane) && loc == 3 && lane == 1);
    assert(!flat_attribute(vs, m.inputs[0], 1, loc, lane));
    assert(!flat_attribute(vs, m.inputs[1], 2, loc, lane));
    vs.code[0].src[0].neg = true;
    assert(!flat_attribute(vs, m.inputs[0], 2, loc, lane));
    vs.code[0].src[0].neg = false;
    vs.emit(Op::kMov, odst(vary, 4), isrc(attr));
    assert(!flat_attribute(vs, m.inputs[0], 2, loc, lane));
    assert(!specialize_fragment(vs, out, unknown));
    printf("Fragment specialization matched %u JIT executions and rejected unsafe cases\n", specialized);
}
