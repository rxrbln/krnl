// Host test of the VideoCore IV QPU encoder, decoder and validator, compared with Mesa's encoder where its sources are
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/qpu.h"

#include <cstdio>
#include <cstring>
#include <vector>

#ifdef VC4_MESA_CHECK
#include "vc4_qpu_defines.h"
extern "C" { // vc4_qpu.h
struct qpu_reg {
    enum qpu_mux mux;
    uint8_t addr;
};
uint64_t qpu_NOP(void);
uint64_t qpu_a_alu2(enum qpu_op_add op, struct qpu_reg dst, struct qpu_reg src0, struct qpu_reg src1);
uint64_t qpu_m_alu2(enum qpu_op_mul op, struct qpu_reg dst, struct qpu_reg src0, struct qpu_reg src1);
uint64_t qpu_load_imm_ui(struct qpu_reg dst, uint32_t val);
uint64_t qpu_branch(uint32_t cond, uint32_t target);
uint64_t qpu_m_rot(struct qpu_reg dst, struct qpu_reg src, int rot);
uint32_t qpu_encode_small_immediate(uint32_t i);
}
#endif

using namespace fb::vc4::qpu;

namespace {

int failures = 0, checks = 0;
#define EXPECT(c, ...)                                                                                                 \
    do {                                                                                                               \
        ++checks;                                                                                                      \
        if (!(c)) {                                                                                                    \
            if (++failures <= 40) std::printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #c), std::printf(__VA_ARGS__), std::printf("\n"); \
        }                                                                                                              \
    } while (0)

uint64_t rnd() {
    static uint64_t s = 0x9e3779b97f4a7c15ull;
    s ^= s << 13, s ^= s >> 7, s ^= s << 17;
    return s;
}

void t_round_trip() {
    int valid = 0;
    for (int k = 0; k < 200000; ++k) {
        const uint64_t w = rnd();
        Instr i;
        if (!decode(w, i)) continue;
        ++valid;
        uint64_t mask = ~0ull; // branches leave some bits unused
        if (i.sig == Sig::kBranch) mask = ~(0xfull << 56);
        uint64_t r = 0;
        EXPECT(encode(i, r) && (r & mask) == (w & mask), "%016llx gives %016llx", (unsigned long long)w, (unsigned long long)r);
        char t[240];
        EXPECT(disasm(w, t, sizeof(t)) < sizeof(t) && !std::strstr(t, "invalid"), "%016llx: %s", (unsigned long long)w, t);
    }
    EXPECT(valid > 50000, "%d valid words", valid);
    uint8_t index;
    for (int k = 0; k < 48; ++k) EXPECT(small_imm(small_imm_value(uint8_t(k)), index) && index == k, "small immediate %d", k);
    EXPECT(!small_imm(16, index) && !small_imm(0x40490fdb, index) && !small_imm(0x43800000, index), "values without an index");
}

#ifdef VC4_MESA_CHECK
void t_mesa() {
    uint64_t w = 0;
    EXPECT(encode(Instr{}, w) && w == qpu_NOP(), "nop %016llx %016llx", (unsigned long long)w, (unsigned long long)qpu_NOP());
    // every operation with every mux and register
    for (int k = 0; k < 20000; ++k) {
        const uint64_t r = rnd();
        const bool mul = r & 1;
        uint32_t op = mul ? 1 + (r >> 1) % 7 : 1 + (r >> 1) % 24;
        if (!mul && op > 8 && op < 12) op = 30 + op % 2;
        const uint8_t m0 = r >> 8 & 7, m1 = r >> 11 & 7, md = r >> 14 & 7, ad = r >> 17 & 63, a = r >> 23 & 31, b = r >> 28 & 31;
        if (md == 4) continue; // r4 is not written by name
        const qpu_reg s0 = {qpu_mux(m0), m0 == 6 ? a : b}, s1 = {qpu_mux(m1), m1 == 6 ? a : b}, d = {qpu_mux(md), ad};
        const uint64_t want = mul ? qpu_m_alu2(qpu_op_mul(op), d, s0, s1) : qpu_a_alu2(qpu_op_add(op), d, s0, s1);
        Instr i;
        const uint8_t dst = md < 6 ? uint8_t(wr::kR0 + md) : ad;
        if (m0 == kMuxA || m1 == kMuxA) i.raddr_a = a;
        if (m0 == kMuxB || m1 == kMuxB) i.raddr_b = b;
        if (mul) i.op_mul = MulOp(op), i.mul_a = m0, i.mul_b = m1, i.waddr_mul = dst, i.cond_mul = Cond::kAlways, i.ws = md == kMuxA;
        else i.op_add = AddOp(op), i.add_a = m0, i.add_b = m1, i.waddr_add = dst, i.cond_add = Cond::kAlways, i.ws = md == kMuxB;
        EXPECT(encode(i, w) && w == want, "op %d %u: %016llx want %016llx", mul, op, (unsigned long long)w, (unsigned long long)want);
    }
    for (int n = 1; n < 16; ++n) {
        Instr i;
        i.sig = Sig::kSmallImm, i.raddr_b = uint8_t(48 + n), i.op_mul = MulOp::kV8min, i.mul_a = i.mul_b = kR1, i.cond_mul = Cond::kAlways, i.waddr_mul = wr::kR2;
        EXPECT(encode(i, w) && w == qpu_m_rot({QPU_MUX_R2, 0}, {QPU_MUX_R1, 0}, n), "rotation %d", n);
    }
    Instr l;
    l.sig = Sig::kLoadImm, l.imm = 0x12345678, l.waddr_add = wr::kR3, l.cond_add = l.cond_mul = Cond::kAlways;
    EXPECT(encode(l, w) && w == qpu_load_imm_ui({QPU_MUX_R3, 0}, 0x12345678), "load immediate");
    const uint32_t conds[13][2] = {{0, QPU_COND_BRANCH_ALL_ZS}, {1, QPU_COND_BRANCH_ALL_ZC}, {2, QPU_COND_BRANCH_ANY_ZS}, {3, QPU_COND_BRANCH_ANY_ZC},
                                   {4, QPU_COND_BRANCH_ALL_NS}, {5, QPU_COND_BRANCH_ALL_NC}, {6, QPU_COND_BRANCH_ANY_NS}, {7, QPU_COND_BRANCH_ANY_NC},
                                   {8, QPU_COND_BRANCH_ALL_CS}, {9, QPU_COND_BRANCH_ALL_CC}, {10, QPU_COND_BRANCH_ANY_CS}, {11, QPU_COND_BRANCH_ANY_CC},
                                   {15, QPU_COND_BRANCH_ALWAYS}};
    for (auto& c : conds) {
        Instr i;
        i.sig = Sig::kBranch, i.br = BrCond(c[0]), i.imm = 0xffffff80u;
        // Mesa makes a branch relative in vc4_qpu_emit.c
        EXPECT(encode(i, w) && (w & ~(QPU_BRANCH_REL | QPU_WS)) == (qpu_branch(c[1], 0xffffff80u) & ~(QPU_BRANCH_REL | QPU_WS)) && (w & QPU_BRANCH_REL),
               "branch %u: %016llx want %016llx", c[0], (unsigned long long)w, (unsigned long long)qpu_branch(c[1], 0xffffff80u));
    }
    for (uint32_t v : {0u, 5u, 15u, 0xfffffff0u, 0xffffffffu, 0x3f800000u, 0x40000000u, 0x43000000u, 0x3b800000u, 0x3f000000u, 0x3f400000u, 17u}) {
        uint8_t index = 0;
        const bool ok = small_imm(v, index);
        const uint32_t m = qpu_encode_small_immediate(v);
        EXPECT(ok == (m != ~0u) && (!ok || m == index), "small immediate %08x: %u, Mesa %u", v, index, m);
    }
    const uint32_t same[][2] = {
        {uint32_t(Sig::kThrsw), QPU_SIG_THREAD_SWITCH}, {uint32_t(Sig::kEnd), QPU_SIG_PROG_END}, {uint32_t(Sig::kWaitSb), QPU_SIG_WAIT_FOR_SCOREBOARD},
        {uint32_t(Sig::kUnlockSb), QPU_SIG_SCOREBOARD_UNLOCK}, {uint32_t(Sig::kLastThrsw), QPU_SIG_LAST_THREAD_SWITCH}, {uint32_t(Sig::kColorLoad), QPU_SIG_COLOR_LOAD},
        {uint32_t(Sig::kLdtmu0), QPU_SIG_LOAD_TMU0}, {uint32_t(Sig::kLdtmu1), QPU_SIG_LOAD_TMU1}, {uint32_t(Sig::kSmallImm), QPU_SIG_SMALL_IMM},
        {uint32_t(AddOp::kFtoi), QPU_A_FTOI}, {uint32_t(AddOp::kItof), QPU_A_ITOF}, {uint32_t(AddOp::kAdd), QPU_A_ADD}, {uint32_t(AddOp::kSub), QPU_A_SUB},
        {uint32_t(AddOp::kShr), QPU_A_SHR}, {uint32_t(AddOp::kAsr), QPU_A_ASR}, {uint32_t(AddOp::kRor), QPU_A_ROR}, {uint32_t(AddOp::kShl), QPU_A_SHL},
        {uint32_t(AddOp::kMin), QPU_A_MIN}, {uint32_t(AddOp::kMax), QPU_A_MAX}, {uint32_t(AddOp::kAnd), QPU_A_AND}, {uint32_t(AddOp::kOr), QPU_A_OR},
        {uint32_t(AddOp::kXor), QPU_A_XOR}, {uint32_t(AddOp::kNot), QPU_A_NOT}, {uint32_t(AddOp::kClz), QPU_A_CLZ}, {uint32_t(AddOp::kV8adds), QPU_A_V8ADDS},
        {uint32_t(AddOp::kFmin), QPU_A_FMIN}, {uint32_t(AddOp::kFmax), QPU_A_FMAX}, {uint32_t(AddOp::kFminabs), QPU_A_FMINABS}, {uint32_t(AddOp::kFmaxabs), QPU_A_FMAXABS},
        {uint32_t(MulOp::kFmul), QPU_M_FMUL}, {uint32_t(MulOp::kMul24), QPU_M_MUL24}, {uint32_t(MulOp::kV8muld), QPU_M_V8MULD}, {uint32_t(MulOp::kV8min), QPU_M_V8MIN},
        {uint32_t(MulOp::kV8max), QPU_M_V8MAX}, {uint32_t(MulOp::kV8adds), QPU_M_V8ADDS}, {uint32_t(MulOp::kV8subs), QPU_M_V8SUBS},
        {uint32_t(Cond::kZs), QPU_COND_ZS}, {uint32_t(Cond::kZc), QPU_COND_ZC}, {uint32_t(Cond::kNs), QPU_COND_NS}, {uint32_t(Cond::kNc), QPU_COND_NC},
        {uint32_t(Cond::kCs), QPU_COND_CS}, {uint32_t(Cond::kCc), QPU_COND_CC},
        {rd::kUnif, QPU_R_UNIF}, {rd::kVary, QPU_R_VARY}, {rd::kXy, QPU_R_XY_PIXEL_COORD}, {rd::kMsRev, QPU_R_MS_REV_FLAGS}, {rd::kVpm, QPU_R_VPM},
        {wr::kUnifAddr, QPU_W_UNIFORMS_ADDRESS}, {wr::kMsRev, QPU_W_MS_FLAGS}, {wr::kStencil, QPU_W_TLB_STENCIL_SETUP}, {wr::kTlbZ, QPU_W_TLB_Z},
        {wr::kTlbColor, QPU_W_TLB_COLOR_ALL}, {wr::kTlbColorMs, QPU_W_TLB_COLOR_MS}, {wr::kVpm, QPU_W_VPM}, {wr::kVpmSetup, QPU_W_VPMVCD_SETUP},
        {wr::kRecip, QPU_W_SFU_RECIP}, {wr::kRsqrt, QPU_W_SFU_RECIPSQRT}, {wr::kExp, QPU_W_SFU_EXP}, {wr::kLog, QPU_W_SFU_LOG}, {wr::kTmu0S, QPU_W_TMU0_S},
        {wr::kTmu0T, QPU_W_TMU0_T}, {wr::kTmu0R, QPU_W_TMU0_R}, {wr::kTmu0B, QPU_W_TMU0_B}, {wr::kTmu1B, QPU_W_TMU1_B},
        {uint32_t(Pack::k16a), QPU_PACK_A_16A}, {uint32_t(Pack::k8888), QPU_PACK_A_8888}, {uint32_t(Pack::k8d), QPU_PACK_A_8D}, {uint32_t(Pack::k32Sat), QPU_PACK_A_32_SAT},
        {uint32_t(Pack::k8888), QPU_PACK_MUL_8888}, {uint32_t(Pack::k8a), QPU_PACK_MUL_8A}, {uint32_t(Pack::k8d), QPU_PACK_MUL_8D},
        {uint32_t(Unpack::k16a), QPU_UNPACK_16A}, {uint32_t(Unpack::k8dRep), QPU_UNPACK_8D_REP}, {uint32_t(Unpack::k8a), QPU_UNPACK_8A}, {uint32_t(Unpack::k8d), QPU_UNPACK_8D}};
    for (size_t k = 0; k < sizeof(same) / sizeof(same[0]); ++k) EXPECT(same[k][0] == same[k][1], "constant %zu: %u, Mesa %u", k, same[k][0], same[k][1]);
}
#endif

Instr nop(Sig s = Sig::kNone) {
    Instr i;
    i.sig = s;
    return i;
}
Instr mov(uint8_t waddr, uint8_t mux, uint8_t ra = rd::kNop, bool file_b = false) {
    Instr i;
    i.op_add = AddOp::kOr, i.cond_add = Cond::kAlways, i.waddr_add = waddr, i.add_a = i.add_b = mux, i.ws = file_b;
    (mux == kMuxB ? i.raddr_b : i.raddr_a) = ra;
    return i;
}
Instr sig(Instr i, Sig s) { return i.sig = s, i; }

struct Case {
    const char* why; // null: valid
    std::vector<Instr> code;
    bool fragment = true, threaded = false;
    bool tail = true;
};
void t_validator() {
    const Instr u0 = mov(wr::kR0, kMuxA, rd::kUnif), color = mov(wr::kTlbColor, kR0), s = mov(wr::kTmu0S, kR0), t = mov(wr::kTmu0T, kR0);
    Instr two = mov(wr::kTmu0S, kR0);
    two.op_mul = MulOp::kV8min, two.cond_mul = Cond::kAlways, two.waddr_mul = wr::kRecip;
    Instr rot;
    rot.sig = Sig::kSmallImm, rot.raddr_b = 49, rot.op_mul = MulOp::kV8min, rot.cond_mul = Cond::kAlways, rot.mul_a = rot.mul_b = kR0, rot.waddr_mul = wr::kR1;
    Instr br;
    br.sig = Sig::kBranch;
    const std::vector<Case> cases = {
        {nullptr, {u0, nop(), color}},
        {nullptr, {mov(wr::kTmu0T, kMuxA, 1), s, nop(Sig::kLdtmu0), color}},
        {"two peripheral accesses", {two, nop(), nop()}},
        {"two uniforms", {t, sig(mov(wr::kTmu0S, kMuxA, rd::kUnif), Sig::kNone), nop(Sig::kLdtmu0)}},
        {"register read right after its write", {mov(3, kR0), mov(wr::kR0, kMuxA, 3)}},
        {nullptr, {mov(3, kR0), mov(wr::kR0, kMuxB, 3)}},
        {nullptr, {mov(3, kR0), nop(), mov(wr::kR0, kMuxA, 3)}},
        {"register read right after its write", {mov(3, kR0, rd::kNop, true), mov(wr::kR0, kMuxB, 3)}},
        {"r4 used too early after an SFU write", {mov(wr::kRecip, kR0), nop(), mov(wr::kR0, kR4)}},
        {nullptr, {mov(wr::kRecip, kR0), nop(), nop(), mov(wr::kR0, kR4)}},
        {"r4 used too early after an SFU write", {mov(wr::kRecip, kR0), mov(wr::kLog, kR0)}},
        {"rotation right after the write of its input", {mov(wr::kR0, kR1), rot}},
        {nullptr, {mov(wr::kR0, kR1), nop(), rot}},
        {"scoreboard wait in the first two instructions", {nop(), color}},
        {"uniform too early after its address", {mov(wr::kUnifAddr, kR0), nop(), u0}},
        {nullptr, {mov(wr::kUnifAddr, kR0), nop(), nop(), u0}},
        {"VPM read too early after its setup", {mov(wr::kVpmSetup, kR0), nop(), nop(), mov(wr::kR0, kMuxA, rd::kVpm)}, false},
        {nullptr, {mov(wr::kVpmSetup, kR0), nop(), nop(), nop(), mov(wr::kR0, kMuxA, rd::kVpm)}, false},
        {"thread switch of a single thread", {nop(Sig::kThrsw), nop(), nop()}},
        {nullptr, {s, nop(Sig::kLastThrsw), nop(), nop(), nop(Sig::kLdtmu0), color}, true, true},
        {"tile buffer access before the last thread switch", {s, nop(), color, nop(Sig::kLastThrsw), nop(), nop(), nop(Sig::kLdtmu0)}, true, true},
        {"TMU result without a lookup", {nop(Sig::kLastThrsw), nop(), nop(), s, nop(Sig::kLdtmu0)}, true, true},
        {"TMU result without a lookup", {nop(Sig::kLdtmu0)}},
        {"TMU results left", {s, nop()}},
        {"no last thread switch", {nop(), nop()}, true, true},
        {"thread switch in the slots of another or of a branch", {nop(Sig::kThrsw), nop(), nop(Sig::kLastThrsw), nop(), nop()}, true, true},
        {"branch in the slots of another or of a thread switch", {br, nop(), br, nop(), nop(), nop()}},
        {"program end in the slots of a branch or thread switch", {br, nop(), nop()}},
        {nullptr, {br, nop(), nop(), nop()}},
        {"register write in the program end", {sig(mov(3, kR0), Sig::kEnd), nop(), nop()}, true, false, false},
        {"peripheral read at the program end", {nop(Sig::kEnd), u0, nop()}, true, false, false},
        {"peripheral write at the program end", {nop(Sig::kEnd), mov(wr::kVpm, kR0), nop()}, false, false, false},
        {"register 14 at the program end", {nop(Sig::kEnd), nop(), mov(14, kR0)}, true, false, false},
        {"Z write in the last instruction", {nop(), nop(), nop(Sig::kWaitSb), nop(Sig::kEnd), nop(), mov(wr::kTlbZ, kR0)}, true, false, false},
        {"code after the program end", {nop(Sig::kEnd), nop(), nop(), nop()}, true, false, false},
        {"no program end", {nop(), nop()}, true, false, false},
        {"no program end", {nop(Sig::kEnd), nop()}, true, false, false},
    };
    for (size_t k = 0; k < cases.size(); ++k) {
        const Case& c = cases[k];
        std::vector<uint64_t> w;
        for (const Instr& i : c.code) {
            w.push_back(0);
            EXPECT(encode(i, w.back()), "case %zu", k);
        }
        if (c.tail)
            for (Sig x : {Sig::kEnd, Sig::kNone, Sig::kNone}) w.push_back(0), encode(nop(x), w.back());
        const char* why = nullptr;
        const bool ok = validate(w.data(), uint32_t(w.size()), c.fragment, c.threaded, &why);
        EXPECT(ok == !c.why && (ok || !std::strcmp(why, c.why)), "case %zu: %s, want %s", k, ok ? "valid" : why, c.why ? c.why : "valid");
    }
}

} // namespace

int main() {
    t_round_trip();
#ifdef VC4_MESA_CHECK
    t_mesa();
#endif
    t_validator();
    std::printf("%s: %d checks, %d failures\n", failures ? "FAIL" : "PASS", checks, failures);
    return failures ? 1 : 0;
}
