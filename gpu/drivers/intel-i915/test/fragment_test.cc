// Host test. Link with gpu/core/shader/ir.cc using -Iinclude -Iuser -Igpu -Ii2c.
// SPDX-License-Identifier: GPL-2.0-only
#include "drivers/intel-i915/fragment.h"
#include "drivers/intel-i915/test/emu.h"
#include <cassert>
#include <cstdlib>

namespace usr {
void* malloc(size_t n) { return std::malloc(n); }
void free(void* p) { std::free(p); }
} // namespace usr

namespace sh = gpu::shader;
using namespace fb::i915;

static sh::Module module() {
    sh::Module m;
    m.stage = sh::Stage::kFragment;
    m.input(sh::Sem::kColor);
    m.output(sh::Sem::kColor);
    return m;
}

static void reject(const sh::Module& m, const char* expected) {
    Commands c;
    const char* why = nullptr;
    assert(!lower_fragment(c, 1, m, nullptr, 0, &why));
    assert(why && std::strstr(why, expected));
}

static emu::Color execute(const sh::Module& m) {
    Commands c;
    assert(lower_fragment(c, 1, m, nullptr, 0));
    emu::Shader p;
    p.fail = [](const char*, uint32_t, uint32_t) { std::abort(); };
    p.dw.assign(c.dw + c.begin(kProgram) + 1, c.dw + c.n);
    p.verify();
    emu::Color t[11]{}, constants[kConsts]{};
    t[kTDiffuse] = {{0.125, 0.25, 0.25, 0.125}};
    for (unsigned i = 0; i < m.imm.size(); ++i) {
        float f;
        std::memcpy(&f, c.dw + 2 + i, sizeof(f));
        constants[i / 4].c[i % 4] = f;
    }
    return p.run(t, constants, m.imm.empty() ? 0 : c.dw[1], [](uint32_t unit, uint32_t, bool project, const emu::Color*) {
        assert(!unit && project);
        return emu::Color{{1, 0, 0, 1}};
    });
}

int main() {
    auto m = module();
    m.temp(32);
    auto k = sh::msrc(m.imm_f(1, 1, 1, 1));
    m.emit(sh::Op::kMov, sh::rdst(0), sh::isrc(0));
    for (unsigned i = 1; i < 32; ++i) m.emit(sh::Op::kMov, sh::rdst(i), sh::rsrc(i - 1));
    m.emit(sh::Op::kDp4, sh::odst(0), sh::rsrc(31), k);
    assert(execute(m).c[0] == 0.75);
    m.code[31].dst.mask = 3;
    reject(m, "unwritten lanes");
    m.code.back().op = sh::Op::kDp2;
    assert(execute(m).c[0] == 0.375);

    auto t = module();
    t.temp();
    t.emit(sh::Op::kTxp, sh::rdst(0), sh::isrc(t.input(sh::Sem::kTexCoord)));
    t.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    assert(execute(t).c[0] == 1);

    auto math = module();
    auto half = sh::msrc(math.imm_f(.5f, .5f, .5f, .5f));
    auto quarter = sh::msrc(math.imm_f(.25f, .25f, .25f, .25f));
    auto one = sh::msrc(math.imm_f(1, 1, 1, 1));
    math.emit(sh::Op::kMad, sh::odst(0), half, sh::neg(quarter), one);
    assert(execute(math).c[0] == .875);
    math.code.clear();
    math.temp();
    for (unsigned i = 0; i < 21; ++i) math.emit(sh::Op::kMad, sh::rdst(0), half, quarter, one);
    math.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    assert(execute(math).c[0] == 1);
    math.code.back().op = sh::Op::kAdd;
    math.code.back().src[0] = half;
    math.code.back().src[1] = one;
    reject(math, "arithmetic limit");

    auto live = module();
    live.temp(13);
    for (unsigned i = 0; i < 13; ++i) live.emit(sh::Op::kMov, sh::rdst(i), sh::isrc(0));
    for (unsigned i = 1; i < 13; ++i) live.emit(sh::Op::kAdd, sh::rdst(0), sh::rsrc(0), sh::rsrc(i));
    live.emit(sh::Op::kMov, sh::odst(0), sh::rsrc(0));
    reject(live, "register pressure");
    puts("Pineview fragment lowering passed");
}
