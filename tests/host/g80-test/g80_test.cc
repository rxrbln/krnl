// Host tests for the G80 (Tesla) shader compiler: golden encodings, program state, RA invariants and
// differential execution against the IR interpreter on a simulated quad
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only
// Build and run from the repository root: tests/host/run_tests.sh g80_test, or
//   clang++ -std=c++20 -O1 -g -Wall -Wextra -Iinclude -Iuser -Igpu tests/host/g80-test/g80_test.cc gpu/drivers/nv-tesla/cg/*.cc
//     gpu/core/shader/ir.cc gpu/core/shader/interp.cc tests/host/shader-test/host_usr.cc -o objs/host/bin/g80_test
// envydis cross-check (envytools build, e.g. krnl tmp/envytools/build/envydis/envydis):
//   G80_ENVYDIS=<envydis> compares the golden table text; G80_DUMP=<dir> writes every compiled program as
//   <dir>/NNNNN_<name>.{vp,fp}.bin, then
//   for f in <dir>/*.vp.bin; do envydis -m g80 -V g84 -O vp -i -n $f; done | grep -E '\?\?\?|unk|OOPS'
//   for f in <dir>/*.fp.bin; do envydis -m g80 -V g84 -O fp -i -n $f; done | grep -E '\?\?\?|unk|OOPS'

#include "core/shader/glsl.h"
#include "core/shader/interp.h"
#include "core/util/sw_fmt.h"
#include "drivers/nv-tesla/cg/g80.h"
#include "drivers/nv-tesla/cg/g80_cg.h"
#include "core/util/prim_aa.h"
#include "drivers/nv-tesla/cg/lir.h"
#include "sim.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace fb::nvt;
using fb::nv::ImgFmt;
using fb::nv::ImgKind;
using fb::nv::kImgFloat;
using fb::nv::kImgSint;
using fb::nv::kImgSnorm;
using fb::nv::kImgUint;
using fb::nv::kImgUnorm;
namespace ir = gpu::shader;
using ir::File;
using ir::Interp;
using ir::Module;
using ir::Op;
using ir::Sem;
using ir::Stage;
using ir::TexTarget;
using sim::F;
using sim::U;

static int g_fail = 0, g_checks = 0;
#define CHECK(c, ...)                                                                                                  \
    do {                                                                                                               \
        ++g_checks;                                                                                                    \
        if (!(c)) {                                                                                                    \
            ++g_fail;                                                                                                  \
            std::printf("FAIL %s:%d: ", __FILE__, __LINE__);                                                         \
            std::printf(__VA_ARGS__);                                                                                  \
            std::printf("\n");                                                                                         \
        }                                                                                                              \
    } while (0)

// --- golden encodings: words and envydis -m g80 -V g84 text (fp mode unless vp is set) ---
namespace golden {
using namespace g80;
struct G {
    Insn i;
    uint64_t want;
    const char* text;
    bool vp = false;
};
static const G kTable[] = {
        {fadd(1, 2, R(3), false, true), 0x0800c780b0000405ull, "add rn f32 $r1 $r2 neg $r3"},
        {fadd(1, 2, C(2, 5), true, false), 0x04814780b1000405ull, "add rn f32 $r1 neg $r2 c2[0x14]"},
        {fadd_imm(1, 2, 0x3f800000, false, true), 0x03f80003b0400405ull, "add f32 $r1 $r2 neg 0x3f800000"},
        {fmul(1, 2, R(3), true), 0x08000780c0030405ull, "mul rn f32 $r1 $r2 neg $r3"},
        {fmul(1, 2, C(1, 3), false, true), 0x0040c780c0830405ull, "mul rz f32 $r1 $r2 c1[0xc]"},
        {fmul_imm(4, 5, 0x40000000, true), 0x04000003c0008a11ull, "mul f32 $r4 neg $r5 0x40000000"},
        {fmad(1, 2, R(3), R(4), true, false), 0x04010780e0030405ull, "add f32 $r1 neg (mul $r2 $r3) $r4"},
        {fmad(1, 2, C(3, 7), R(4), false, true), 0x08c10780e0870405ull, "add f32 $r1 (mul $r2 c3[0x1c]) neg $r4"},
        {fmad(1, 2, R(3), C(4, 9), false, false), 0x01024780e1030405ull, "add f32 $r1 (mul $r2 $r3) c4[0x24]"},
        {fminmax(1, 2, R(3), true, (FMods{true, false, false, true})), 0x84080780b0030405ull, "max f32 $r1 neg $r2 abs $r3"},
        {fminmax(1, 2, C(1, 2), false, (FMods{false, true, true, false})), 0xa8500780b0820405ull, "min f32 $r1 abs $r2 neg c1[0x8]"},
        {fset(1, kLt, 2, R(3), FMods{}), 0x60004780b0030405ull, "set $r1 l f32 $r2 $r3"},
        {fset(1, kNeu, 2, R(63), (FMods{false, true, false, false})), 0x60134780b03f0405ull, "set $r1 lgu f32 abs $r2 $r63"},
        {cvt(1, 2, kF32F32, kRn, false, false, true), 0xc4084780a0000405ull, "cvt sat f32 $r1 f32 $r2"},
        {cvt(1, 2, kF32F32, kRmi, true, true), 0xec124780a0000405ull, "cvt neg abs rmi f32 $r1 f32 $r2"},
        {cvt(1, 2, kF32S32, kRn), 0x44014780a0000405ull, "cvt rn f32 $r1 s32 $r2"},
        {cvt(1, 2, kF32U32, kRn), 0x44004780a0000405ull, "cvt rn f32 $r1 u32 $r2"},
        {cvt(1, 2, kS32F32, kRz), 0x8c064780a0000405ull, "cvt rzi s32 $r1 f32 $r2"},
        {cvt(1, 2, kU32F32, kRz), 0x84064780a0000405ull, "cvt rzi u32 $r1 f32 $r2"},
        {cvt(1, 2, kU32F32, kRn), 0x84004780a0000405ull, "cvt rni u32 $r1 f32 $r2"},
        {preop(1, 2, true), 0xc0004780b0000405ull, "preex2 f32 $r1 $r2"},
        {preop(1, 2, false), 0xc0000780b0000405ull, "presin f32 $r1 $r2"},
        {sfu(1, 2, kRcp), 0x0000078090000405ull, "rcp f32 $r1 $r2"},
        {sfu(1, 2, kRsq, true, true), 0x4410078090000405ull, "rsqrt f32 $r1 neg abs $r2"},
        {sfu(1, 2, kLg2), 0x6000078090000405ull, "lg2 f32 $r1 $r2"},
        {sfu(1, 2, kSin), 0x8000078090000405ull, "sin f32 $r1 $r2"},
        {sfu(1, 2, kCos), 0xa000078090000405ull, "cos f32 $r1 $r2"},
        {sfu(1, 2, kEx2), 0xc000078090000405ull, "ex2 f32 $r1 $r2"},
        {iadd(1, 2, R(3)), 0x0400c78020000405ull, "add b32 $r1 $r2 $r3"},
        {iadd(1, 63, R(3), false, true), 0x0400c78020407e05ull, "sub b32 $r1 $r63 $r3"},
        {iadd(1, 2, C(1, 4)), 0x0441078021000405ull, "add b32 $r1 $r2 c1[0x10]"},
        {iadd_imm(1, 2, 0xfffffffe), 0x0fffffff203e8405ull, "add b32 $r1 $r2 0xfffffffe"},
        {imad24(1, 2, R(3), R(4)), 0x6001078060030405ull, "add $r1 (mul u24 $r2 $r3) $r4"},
        {iminmax(1, 2, R(3), true, true), 0x8c00078030030405ull, "max s32 $r1 $r2 $r3"},
        {iminmax(1, 2, R(3), false, false), 0xa400078030030405ull, "min u32 $r1 $r2 $r3"},
        {discard_dst(cwrite(iset(0, kNe, 2, R(63), false), 1)), 0x640147d8303f05fdull, "set $c1 # lg u32 $r2 $r63"},
        {iset(1, kLt, 2, C(1, 1), true), 0x6c40478030810405ull, "set $r1 l s32 $r2 c1[0x4]"},
        {logic(1, kAnd, 2, R(3)), 0x04000780d0030405ull, "and b32 $r1 $r2 $r3"},
        {logic(1, kXor, 2, R(3), true, false), 0x04018780d0030405ull, "xor b32 $r1 not $r2 $r3"},
        {logic_imm(1, kAnd, 2, 0x7fffffff), 0x07ffffffd03f0405ull, "and b32 $r1 $r2 0x7fffffff"},
        {logic_imm(1, kOr, 2, 0x80000000), 0x08000003d0000505ull, "or b32 $r1 $r2 0x80000000"},
        {logic_imm(1, kXor, 2, 0x80000000), 0x08000003d0008405ull, "xor b32 $r1 $r2 0x80000000"},
        {inot(1, 2), 0x0402c780d0020405ull, "mov2 b32 $r1 $r2 not $r2"},
        {shift(1, 2, 3, false, false), 0xc400078030030405ull, "shl b32 $r1 $r2 $r3"},
        {shift(1, 2, 3, true, true), 0xec00078030030405ull, "shr s32 $r1 $r2 $r3"},
        {shift_imm(1, 2, 24, true, false), 0xe410078030180405ull, "shr u32 $r1 $r2 0x18"},
        {shift_imm(1, 2, 5, false, false), 0xc410078030050405ull, "shl b32 $r1 $r2 0x5"},
        {mov(1, 2), 0x0403c78010000405ull, "mov b32 $r1 $r2"},
        {mov(1, 2, 2), 0x0400878010000405ull, "(l1) mov b32 $r1 $r2"},
        {mov_imm(1, 0x3f800000), 0x03f8000310008005ull, "mov b32 $r1 0x3f800000"},
        {ld_c(1, 2, 0x123), 0x2480c78010024605ull, "ld $r1 b32 c2[0x48c]"},
        {ld_c(1, 1, 3, 1), 0x2440c78014000605ull, "ld $r1 b32 c1[$a1+0xc]"},
        {ld_a(1, 5), 0x0423c78010000a05ull, "mov b32 $r1 a[0x14]", true},
        {st_o(7, 3), 0x80c0c78000000e01ull, "st b32 o[0x1c] $r3"},
        {st_o(2, 63), 0x80cfc78000000401ull, "st b32 o[0x8] $r63"},
        {ld_l(1, 0x40), 0x40c00780d0008005ull, "ld b32 $r1 l[0x40]"},
        {ld_l(1, 0x10, 1), 0x40c00780d4002005ull, "ld b32 $r1 l[$a1+0x10]"},
        {st_l(0x44, 3), 0x60c00780d000880dull, "st b32 l[0x44] $r3"},
        {st_l(0x8, 3, 1), 0x60c00780d400100dull, "st b32 l[$a1+0x8] $r3"},
        {shl_a(1, 2, 4), 0xc000078000040405ull, "shl $a1 $r2 0x4"},
        {nop(), 0xe0000000f0000001ull, "(never) nop"},
        {set_exit(nop()), 0xe0000001f0000001ull, "exit (never) nop"},
        {set_join(nop()), 0xe0000002f0000001ull, "join (never) nop"},
        {interp(1, 0xc, kLinear, false), 0x0000078080030005ull, "interp $r1 v[0xc]"},
        {interp(1, 0x10, kPerspective, false, 3), 0x0002078080040605ull, "interp $r1 v[0x10] $r3"},
        {interp(1, 0x14, kPerspective, true, 3), 0x0003078080050605ull, "interp $r1 cent v[0x14] $r3"},
        {interp(1, 0x18, kFlat, false), 0x0004078080060005ull, "interp $r1 flat v[0x18]"},
        {interp(1, 0x3fc, kFlat, false), 0x0004078080ff0005ull, "interp $r1 flat v[0x3fc]"},
        {quadop(1, 2, 2, 0x99, 4), 0x89808780c0140405ull, "quadop f32 sub subr sub subr $r1 dx $r2 $r2"},
        {quadop(1, 2, 2, 0xa5, 5), 0x8a408780c0150405ull, "quadop f32 sub sub subr subr $r1 dy $r2 $r2"},
        {quadop(1, 2, 63, 0, 2), 0x800fc780c0020405ull, "quadop f32 add add add add $r1 l2 $r2 $r63"},
        {discard_dst(cwrite(quadop(0, 2, 2, 0x55, 1), 2)), 0x854087e8c01105fdull, "quadop f32 subr subr subr subr $c2 # l1 $r2 $r2"},
        {tex(4, kTexAuto, 3, 2, 0xf, false), 0x0000c780f6460611ull, "texauto all $r4:$r5:$r6:$r7 $t3 $s3 $r4:$r5 0x0 0x0 0x0"},
        {tex(4, kTexBias, 3, 3, 0x9, false), 0x20008780f2860611ull, "texbias all $r4:#:#:$r5 $t3 $s3 $r4:$r5:$r6 0x0 0x0 0x0"},
        {tex(4, kTexLod, 1, 4, 0x1, true), 0x40000780fac20211ull, "texlod cube all $r4:#:#:# $t1 $s1 $r4:$r5:$r6:$r7"},
        {tex(4, kTexFetch, 2, 3, 0xf, false), 0x0000c780f7840411ull, "texfetch all $r4:$r5:$r6:$r7 $t2 $s2 $r4:$r5:$r6 0x0 0x0 0x0"},
        {tex(4, kTexSize, 5, 1, 0x7, false), 0x60004780f60a0a11ull, "texsize all $r4:$r5:$r6:# $t5 $s5 $r4"},
        {tex(8, kTexAuto, 15, 3, 0x6, true, true), 0x00004788fc9e1e21ull, "texauto cube all deriv #:$r8:$r9:# $t15 $s15 $r8:$r9:$r10"},
        {with_target(flow(kBra, true), 0x48), 0x0000078010009003ull, "bra 0x48"},
        {with_pred(with_target(flow(kBra, true), 0x40008), (Pred{kEq, 2})), 0x0000610010001003ull, "(e $c2) bra 0x40008"},
        {with_target(flow(kJoinAt, false), 0x100), 0x00000000a0020003ull, "joinat 0x100"},
        {with_target(flow(kPreBrk, false), 0x80), 0x0000000040010003ull, "breakaddr 0x80"},
        {flow(kBrk, true), 0x0000078050000003ull, "break"},
        {with_pred(flow(kBrk, true), (Pred{kNe, 1})), 0x0000128050000003ull, "(lg $c1) break"},
        {flow(kDiscard, true), 0x0000078000000003ull, "discard"},
        {with_pred(flow(kDiscard, true), (Pred{kNe, 3})), 0x0000328000000003ull, "(lg $c3) discard"},
        {flow(kQuadOn, false), 0x0000000060000003ull, "quadon"},
        {flow(kQuadPop, false), 0x0000000070000003ull, "quadpop"},
        {with_pred(mov(1, 2), (Pred{kNe, 1})), 0x0403d28010000405ull, "(lg $c1) mov b32 $r1 $r2"},
};
// compute programs (envydis -O cp)
static const G kCp[] = {
        {ld_s(5, 0x10, 1), 0x4400c78014000815ull, "ld $r5 b32 s[$a1+0x10]"},
        {st_s(0x10, 5, 1), 0xe421478004000801ull, "st b32 s[$a1+0x10] $r5"},
        {ld_s_u16(5, 0xc), 0x4400478010000c15ull, "ld $r5 u16 s[0xc]"},
        {ld_g(5, 3, 2), 0x80c00780d0030415ull, "ld b32 $r5 g3[$r2]"},
        {st_g(3, 2, 5), 0xa0c00780d0030415ull, "st b32 g3[$r2] $r5"},
        {atom_g(5, 3, 2, 4, kAtomAdd, false), 0xe0c00780d1840415ull, "ld add u32 $r5 g3[$r2] $r4"},
        {atom_g(5, 3, 2, 4, kAtomCas, false, 6), 0xe0c18788d1840415ull, "cas b32 $r5 g3[$r2] $r4 $r6"},
        {atom_g(5, 3, 2, 4, kAtomMin, true), 0xe0e0079cd1840415ull, "ld min s32 $r5 g3[$r2] $r4"},
        {atom_g(5, 3, 2, 4, kAtomExch, false), 0xe0c00784d1840415ull, "exch b32 $r5 g3[$r2] $r4"},
        {bar_sync(), 0x0000400086000003ull, "bar inc wait 0x0 all"},
        {ld_g(5, 3, 2, kGU8), 0x80000780d0030415ull, "ld u8 $r5 g3[$r2]"},
        {ld_g(5, 3, 2, kGS16), 0x80600780d0030415ull, "ld s16 $r5 g3[$r2]"},
        {st_g(3, 2, 5, kGU8), 0xa0000780d0030415ull, "st u8 g3[$r2] $r5"},
        {st_g(3, 2, 5, kGU16), 0xa0400780d0030415ull, "st u16 g3[$r2] $r5"},
        {field(cvt(0, 0, kF32F16, kRn), kPosD, 5) | Insn{9} << kPosA, 0xc4000780a0001215ull, "cvt f32 $r5 f16 $r4h"},
        {field(cvt(0, 0, kF16F32, kRn), kPosD, 10) | Insn{4} << kPosA, 0xc0004780a0000829ull, "cvt rn f16 $r5l f32 $r4"},
};
} // namespace golden

static std::string envydis_text(const char* tool, const std::vector<uint32_t>& words, const char* mode) {
    const char* path = "objs/host/bin/g80_golden.bin";
    if (FILE* f = std::fopen(path, "wb")) {
        std::fwrite(words.data(), 4, words.size(), f);
        std::fclose(f);
    }
    std::string cmd = std::string(tool) + " -m g80 -V g84 -O " + mode + " -i -n " + path;
    std::string out;
    if (FILE* p = popen(cmd.c_str(), "r")) {
        char buf[512];
        while (std::fgets(buf, sizeof(buf), p)) out += buf;
        pclose(p);
    }
    std::remove(path);
    return out;
}

// Strips "addr: w0 w1 [B]" from an envydis line
static std::string dis_body(const std::string& line) {
    size_t p = line.find(':');
    if (p == std::string::npos) return line;
    std::string s = line.substr(p + 1);
    for (int k = 0; k < 2; ++k) {
        s.erase(0, s.find_first_not_of(' '));
        s.erase(0, s.find(' '));
    }
    s.erase(0, s.find_first_not_of(' '));
    if (s.size() > 2 && s[0] == 'B' && s[1] == ' ') s.erase(0, s.find_first_not_of(' ', 1));
    while (!s.empty() && (s.back() == '\n' || s.back() == ' ')) s.pop_back();
    return s;
}

static void golden_checks() {
    for (const auto& g : golden::kTable)
        CHECK(g.i == g.want, "golden %s: %016llx want %016llx", g.text, (unsigned long long)g.i, (unsigned long long)g.want);
    for (const auto& g : golden::kCp)
        CHECK(g.i == g.want, "golden %s: %016llx want %016llx", g.text, (unsigned long long)g.i, (unsigned long long)g.want);
    const char* tool = std::getenv("G80_ENVYDIS");
    if (!tool) return;
    for (int mode = 0; mode < 3; ++mode) {
        std::vector<uint32_t> w;
        std::vector<const golden::G*> gs;
        if (mode == 2) {
            for (const auto& g : golden::kCp) w.push_back(g80::lo(g.i)), w.push_back(g80::hi(g.i)), gs.push_back(&g);
        } else {
            for (const auto& g : golden::kTable)
                if (g.vp == bool(mode)) w.push_back(g80::lo(g.i)), w.push_back(g80::hi(g.i)), gs.push_back(&g);
        }
        const std::string out = envydis_text(tool, w, mode == 2 ? "cp" : mode ? "vp" : "fp");
        size_t pos = 0, k = 0;
        while (pos < out.size() && k < gs.size()) {
            const size_t e = out.find('\n', pos);
            const std::string line = out.substr(pos, e == std::string::npos ? std::string::npos : e - pos);
            pos = e == std::string::npos ? out.size() : e + 1;
            const std::string body = dis_body(line);
            CHECK(body == gs[k]->text, "envydis: '%s' want '%s'", body.c_str(), gs[k]->text);
            ++k;
        }
        CHECK(k == gs.size(), "envydis printed %zu of %zu golden instructions", k, gs.size());
    }
}

// --- fake sampler shared by both sides ---
struct TexIn {
    float c[3] = {};
    int32_t ic[3] = {};
    uint32_t layer = 0;
    float ref = 0, lod = 0, bias = 0, dx[3] = {}, dy[3] = {};
    int32_t ilod = 0;
    int32_t off[3] = {}; // texel offsets
};

static void sample(unsigned unit, bool fetch, bool shadow, const TexIn& t, uint32_t out[4]) {
    if (fetch) {
        for (unsigned k = 0; k < 4; ++k)
            out[k] = uint32_t((t.ic[0] + t.off[0]) * 3 + (t.ic[1] + t.off[1]) * 5 + (t.ic[2] + t.off[2]) * 7 + int32_t(t.layer) * 11 +
                              t.ilod * 13 + int32_t(k + unit));
        return;
    }
    float g = 0;
    for (unsigned k = 0; k < 3; ++k) g += 0.11f * std::fabs(t.dx[k]) + 0.07f * std::fabs(t.dy[k]);
    const float base = 0.13f * t.c[2] + 0.5f * float(t.layer) + float(unit) + 0.3f * (t.lod + t.bias) + g +
                       0.017f * float(t.off[0]) + 0.029f * float(t.off[1]) + 0.041f * float(t.off[2]);
    for (unsigned k = 0; k < 4; ++k) out[k] = U(0.37f * t.c[0] * float(k + 1) + 0.21f * t.c[1] * float(k + 2) + base + 0.05f * k);
    if (shadow) {
        const float r = t.ref - 0.25f * (t.c[0] + t.c[1] + t.c[2]) - 0.1f * float(t.layer);
        // Result through a luminance depth-mode swizzle (RRR1), applied by the sampler and the TIC alike
        out[0] = out[1] = out[2] = U(r < 0 ? 0.0f : r > 1 ? 1.0f : r), out[3] = U(1.0f);
    }
}

static void normalize3(float* c) {
    float m = std::fmax(std::fabs(c[0]), std::fmax(std::fabs(c[1]), std::fabs(c[2])));
    for (unsigned k = 0; k < 3; ++k) c[k] = c[k] * (1.0f / m);
}

struct TInfo {
    unsigned nc;
    bool array, cube, shadow;
};
static TInfo tinfo(TexTarget t) {
    switch (t) {
    case TexTarget::k1D:
    case TexTarget::kBuffer: return {1, false, false, false};
    case TexTarget::k2D:
    case TexTarget::k2DMS:
    case TexTarget::kRect: return {2, false, false, false};
    case TexTarget::k2DMSArray: return {2, true, false, false};
    case TexTarget::k3D: return {3, false, false, false};
    case TexTarget::kCube: return {3, false, true, false};
    case TexTarget::k1DArray: return {1, true, false, false};
    case TexTarget::k2DArray: return {2, true, false, false};
    case TexTarget::kCubeArray: return {3, true, true, false};
    case TexTarget::kShadow1D: return {1, false, false, true};
    case TexTarget::kShadow2D: return {2, false, false, true};
    case TexTarget::kShadowCube: return {3, false, true, true};
    case TexTarget::kShadow2DArray: return {2, true, false, true};
    case TexTarget::kShadowRect: return {2, false, false, true};
    case TexTarget::kShadow1DArray: return {1, true, false, true};
    }
    return {2, false, false, false};
}

// G80 array layer: nearest integer, negative and NaN to 0, at most 511 (512 layers)
static uint32_t layer_g80(float f) {
    if (!(f > 0)) return 0;
    const float r = std::nearbyint(f);
    return r > 511.0f ? 511 : uint32_t(r);
}

static void txs_values(uint32_t lod, uint32_t v[4]) {
    v[0] = 64u >> (lod & 7), v[1] = 32u >> (lod & 7), v[2] = 4, v[3] = 7;
}

// Multisampled units: 2, 4 or 8 samples by unit; the hardware samples the image of (w << sx) x (h << sy) texels
struct MsUnit {
    uint32_t sx, sy, n;
};
static MsUnit ms_unit(unsigned unit) {
    const MsUnit k[3] = {{1, 0, 2}, {1, 1, 4}, {2, 1, 8}};
    return k[unit % 3];
}
// Mesa nv50_tex.c msaa_sample_xy_offsets
static void ms_offset(const MsUnit& m, uint32_t s, int32_t& dx, int32_t& dy) {
    static const int32_t k2[2][2] = {{0, 0}, {1, 0}}, k4[4][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 1}},
                         k8[8][2] = {{0, 0}, {1, 0}, {0, 1}, {1, 1}, {2, 0}, {3, 0}, {2, 1}, {3, 1}};
    const int32_t(*t)[2] = m.n == 2 ? k2 : m.n == 4 ? k4 : k8;
    dx = t[s % m.n][0], dy = t[s % m.n][1];
}
static void ms_cbuf(std::vector<uint8_t>& c0) {
    if (c0.size() < 0x20 + 16 * 16) c0.resize(0x20 + 16 * 16);
    for (unsigned u = 0; u < 16; ++u) {
        const MsUnit m = ms_unit(u);
        const uint32_t w[4] = {m.sx, m.sy, (1u << m.sx) - 1, (1u << m.sy) - 1};
        std::memcpy(c0.data() + 0x20 + 16 * u, w, sizeof w);
    }
}

// IR side: explicit derivatives are taken from the quad of offset coordinates (G80 has no derivative input)
static void ir_tex(void*, const ir::interp::TexReq& q) {
    const TInfo ti = tinfo(q.target);
    const bool ms = ir::is_ms(q.target);
    if (q.op == Op::kTxs) {
        for (unsigned l = 0; l < 4; ++l) {
            uint32_t v[4];
            txs_values(q.src[0]->v[0][l], v);
            if (ms) v[0] >>= ms_unit(q.unit).sx, v[1] >>= ms_unit(q.unit).sy;
            for (unsigned k = 0; k < 4; ++k) q.dst->v[k][l] = v[k];
        }
        return;
    }
    TexIn in[4];
    for (unsigned l = 0; l < 4; ++l) {
        TexIn& t = in[l];
        const auto* s0 = q.src[0];
        if (q.op == Op::kTxf) {
            for (unsigned k = 0; k < ti.nc; ++k) t.ic[k] = int32_t(s0->v[k][l]);
            if (ti.array) t.layer = s0->v[ti.nc][l];
            t.ilod = int32_t(q.src[1]->v[0][l]);
            if (ms) { // sample ilod of texel (x, y) in the sample image, level 0
                int32_t dx, dy;
                const MsUnit m = ms_unit(q.unit);
                ms_offset(m, uint32_t(t.ilod), dx, dy);
                t.ic[0] = int32_t(uint32_t(t.ic[0]) << m.sx) + dx, t.ic[1] = int32_t(uint32_t(t.ic[1]) << m.sy) + dy;
                t.ilod = 0;
            }
            continue;
        }
        const float w = q.op == Op::kTxp ? F(s0->v[3][l]) : 1.0f;
        for (unsigned k = 0; k < ti.nc; ++k) t.c[k] = F(s0->v[k][l]) * (1.0f / w);
        if (ti.array) t.layer = layer_g80(F(s0->v[ti.nc][l]));
        if (ti.shadow) {
            const unsigned rc = ti.nc + ti.array;
            t.ref = F(s0->v[rc][l]) * (rc == 3 ? 1.0f : 1.0f / w);
        }
        if (q.op == Op::kTxl) t.lod = F(q.src[1]->v[0][l]);
        if (q.op == Op::kTxb) t.bias = F(q.src[1]->v[0][l]);
        if (ti.cube) normalize3(t.c);
    }
    for (unsigned l = 0; l < 4; ++l) {
        TexIn& t = in[l];
        if (q.op == Op::kTxd && !q.quad) { // vertex stage: lod from the longer gradient in texels of level 0
            uint32_t sz[4];
            txs_values(0, sz);
            const bool rect = q.target == TexTarget::kRect || q.target == TexTarget::kShadowRect;
            float s[3];
            for (unsigned k = 0; k < 3; ++k) s[k] = rect ? 1.0f : float(sz[ti.cube ? 0 : k]);
            if (ti.cube) {
                float ma = 0;
                for (unsigned k = 0; k < 3; ++k) ma = std::fmax(ma, std::fabs(F(q.src[0]->v[k][l])));
                for (float& x : s) x *= 0.5f / ma;
            }
            float r[2] = {};
            for (unsigned g = 0; g < 2; ++g)
                for (unsigned k = 0; k < ti.nc; ++k) {
                    const float d = F(q.src[1 + g]->v[k][l]) * s[k];
                    r[g] += d * d;
                }
            t.lod = 0.5f * std::log2(std::fmax(std::fmax(r[0], r[1]), 0x1p-60f));
        } else if (q.op == Op::kTxd) { // quad of positions around lane l: x neighbours at +-ddx, y neighbours at +-ddy
            float p[4][3] = {};
            for (unsigned j = 0; j < 4; ++j)
                for (unsigned k = 0; k < ti.nc; ++k) {
                    float c = F(q.src[0]->v[k][l]);
                    if ((j & 1) != (l & 1)) c = (j & 1) ? c + F(q.src[1]->v[k][l]) : c - F(q.src[1]->v[k][l]);
                    if ((j & 2) != (l & 2)) c = (j & 2) ? c + F(q.src[2]->v[k][l]) : c - F(q.src[2]->v[k][l]);
                    p[j][k] = c;
                }
            if (ti.cube)
                for (auto& x : p) normalize3(x);
            for (unsigned k = 0; k < ti.nc; ++k) t.dx[k] = p[1][k] - p[0][k], t.dy[k] = p[2][k] - p[0][k];
        } else if (q.quad && q.op != Op::kTxl && q.op != Op::kTxf) {
            for (unsigned k = 0; k < ti.nc; ++k) t.dx[k] = in[1].c[k] - in[0].c[k], t.dy[k] = in[2].c[k] - in[0].c[k];
        }
    }
    for (unsigned l = 0; l < 4; ++l) {
        uint32_t o[4];
        if (q.offset)
            for (unsigned k = 0; k < 3; ++k) in[l].off[k] = q.offset[k];
        sample(q.unit, q.op == Op::kTxf, ti.shadow, in[l], o);
        for (unsigned k = 0; k < 4; ++k) q.dst->v[k][l] = o[k];
    }
}

// HW side: arguments x, y, z, layer (integer), reference, bias / lod (texture.rst); target from the TIC
// Graphics storage buffers: the interpreter reads them with LdG, the simulator through the R32UI buffer TICs at
// kG80SbufTic + binding; dwords outside a buffer read 0
static std::vector<uint32_t> g_gsb[kG80GfxSbufs];
static uint32_t gsb_word(unsigned b, uint32_t i) { return b < kG80GfxSbufs && i < g_gsb[b].size() ? g_gsb[b][i] : 0; }
static void ir_gfx_mem(void*, const ir::interp::MemReq& q) {
    if (q.op != Op::kLdG) return;
    for (unsigned l = 0; l < ir::interp::kLanes; ++l) {
        if (!(q.lanes >> l & 1)) continue;
        const uint32_t a = q.src[0]->v[0][l];
        for (unsigned c = 0; c < 4; ++c)
            if (q.mask >> c & 1) q.dst->v[c][l] = (a & 3) ? 0 : gsb_word(q.unit, a / 4 + c);
    }
}

static void hw_tex(void* user, const sim::TexOp& t, uint32_t out[4][4]) {
    if (t.unit >= kG80SbufTic && t.unit < kG80FetchTic) {
        for (unsigned l = 0; l < 4; ++l) out[0][l] = gsb_word(t.unit - kG80SbufTic, t.arg[0][l]);
        return;
    }
    const unsigned unit = t.unit >= kG80FetchTic ? 16 + t.unit - kG80FetchTic : t.unit; // fetch bindings 16..31
    const Module* m = static_cast<const Module*>(user);
    TexTarget target = TexTarget::k2D;
    for (const auto& s : m->samplers)
        if (s.unit == unit) target = s.target;
    const TInfo ti = tinfo(target);
    if (t.kind == 4) {
        for (unsigned l = 0; l < 4; ++l) {
            uint32_t v[4];
            txs_values(t.arg[0][l], v);
            for (unsigned c = 0; c < 4; ++c) out[c][l] = v[c];
        }
        return;
    }
    TexIn in[4];
    for (unsigned l = 0; l < 4; ++l) {
        TexIn& x = in[l];
        unsigned k = ti.nc;
        if (t.kind == 3) {
            for (unsigned c = 0; c < ti.nc; ++c) x.ic[c] = int32_t(t.arg[c][l]);
            if (ti.array) x.layer = t.arg[k++][l];
            x.ilod = int32_t(t.arg[k][l]);
            continue;
        }
        for (unsigned c = 0; c < ti.nc; ++c) x.c[c] = F(t.arg[c][l]);
        if (ti.cube) normalize3(x.c);
        if (ti.array) x.layer = t.arg[k++][l];
        if (ti.shadow) x.ref = F(t.arg[k++][l]);
        if (t.kind == 1) x.bias = F(t.arg[k++][l]);
        if (t.kind == 2) x.lod = F(t.arg[k++][l]);
    }
    if (t.quad && (t.kind == 0 || t.kind == 1))
        for (unsigned l = 0; l < 4; ++l)
            for (unsigned c = 0; c < ti.nc; ++c) in[l].dx[c] = in[1].c[c] - in[0].c[c], in[l].dy[c] = in[2].c[c] - in[0].c[c];
    for (unsigned l = 0; l < 4; ++l) {
        uint32_t o[4];
        for (unsigned k = 0; k < 3; ++k) in[l].off[k] = t.off[k];
        sample(unit, t.kind == 3, ti.shadow && t.kind != 3, in[l], o);
        for (unsigned c = 0; c < 4; ++c) out[c][l] = o[c];
    }
}

// --- differential runner ---
struct Rng {
    uint64_t s;
    uint32_t next() {
        s ^= s << 13, s ^= s >> 7, s ^= s << 17;
        return uint32_t(s);
    }
    float f(float lo, float hi) { return lo + (hi - lo) * float(next() & 0xffffff) / float(0x1000000); }
};

struct Inputs {
    std::vector<uint32_t> v; // per input / component / lane raw IR values
    float inv_w[4] = {1, 1, 1, 1};
    float frag_y_scale = 1, frag_y_off = 0, pc_scale = 1, pc_off = 0;
};

static bool close_bits(uint32_t a, uint32_t b, float rel, bool exact) {
    if (a == b) return true;
    const float x = F(a), y = F(b);
    if (exact || !std::isfinite(x) || !std::isfinite(y)) return false;
    return std::fabs(x - y) <= rel * std::fmax(1.0f, std::fmax(std::fabs(x), std::fabs(y)));
}

struct RunOpts {
    G80Options cg;
    float rel = 2e-4f;
    bool exact = false; // integer results
    uint32_t lanes = 0xf;
    bool quiet = false;
};

using Gen = void (*)(Rng&, const Module&, Inputs&);

static void gen_default(Rng& r, const Module& m, Inputs& in) {
    in.v.assign(m.inputs.size() * 16, 0);
    for (size_t i = 0; i < m.inputs.size(); ++i)
        for (unsigned c = 0; c < 4; ++c)
            for (unsigned l = 0; l < 4; ++l) {
                uint32_t& x = in.v[(i * 4 + c) * 4 + l];
                switch (m.inputs[i].sem) {
                case Sem::kVertexId:
                case Sem::kInstanceId: x = r.next() & 0xffff; break;
                case Sem::kFrontFace: x = (r.next() & 1) ? ~0u : 0u; break;
                default: x = U(r.f(-2.0f, 2.0f)); break;
                }
            }
    for (unsigned l = 0; l < 4; ++l) in.inv_w[l] = r.f(0.25f, 2.0f);
}

static unsigned popc(unsigned m) { return unsigned(__builtin_popcount(m)); }

// VP a[] slot of input i component c from VP_ATTR_EN / builtin enables (driver contract), -1 if absent
static std::vector<int> vp_input_slots(const Module& m, const G80Program& p) {
    std::vector<int> s(m.inputs.size() * 4, -1);
    int slot = 0;
    for (unsigned loc = 0; loc < 16; ++loc) {
        const unsigned nib = (p.attr_en[loc / 8] >> (4 * (loc % 8))) & 0xf;
        for (unsigned c = 0; c < 4; ++c) {
            if (!((nib >> c) & 1)) continue;
            for (size_t i = 0; i < m.inputs.size(); ++i)
                if (m.inputs[i].sem == Sem::kGeneric && m.inputs[i].index == loc) s[i * 4 + c] = slot;
            ++slot;
        }
    }
    const Sem sys[2] = {Sem::kVertexId, Sem::kInstanceId};
    const uint32_t bits[2] = {0x1, 0x10};
    for (unsigned k = 0; k < 2; ++k)
        if (p.builtin_en & bits[k]) {
            for (size_t i = 0; i < m.inputs.size(); ++i)
                if (m.inputs[i].sem == sys[k]) s[i * 4] = slot;
            ++slot;
        }
    return s;
}

static void dump(const char* name, const Module& m, const G80Program& prog) {
    const char* dir = std::getenv("G80_DUMP");
    if (!dir) return;
    static unsigned seq;
    char path[512];
    std::snprintf(path, sizeof(path), "%s/%05u_", dir, seq++);
    size_t n = std::strlen(path);
    for (const char* c = name; *c && n + 12 < sizeof(path); ++c) path[n++] = (std::isalnum(*c) || *c == '_') ? *c : '-';
    std::snprintf(path + n, sizeof(path) - n, m.stage == Stage::kFragment ? ".fp.bin" : m.stage == Stage::kCompute ? ".cp.bin" : ".vp.bin");
    if (FILE* f = std::fopen(path, "wb")) {
        std::fwrite(prog.code.begin(), 4, prog.code.size(), f);
        std::fclose(f);
    }
}

// Runs module m through the IR interpreter and through g80_compile + simulator; compares outputs
// expect: optional colour 0 values the IR must produce (GLSL frontend cases)
static bool diff_run(const char* name, const Module& m, Gen gen, unsigned trials, const RunOpts& o,
                     const std::vector<uint8_t>* cbufs = nullptr, G80Program* out_prog = nullptr,
                     const float* expect = nullptr) {
    const char* err = nullptr;
    if (!ir::validate(m, &err)) {
        CHECK(false, "%s: invalid module: %s", name, err);
        return false;
    }
    G80Program prog;
    if (!g80_compile(m, o.cg, prog, &err)) {
        CHECK(false, "%s: compile failed: %s", name, err);
        return false;
    }
    CHECK(prog.alloc_temp >= 4 && prog.alloc_temp <= 63 && prog.local_bytes <= o.cg.max_local_bytes, "%s: program limits", name);
    dump(name, m, prog);
    ir::interp::Program* ip = ir::interp::create(m);
    ir::interp::Machine im;
    CHECK(ip && im.bind(ip), "%s: interp bind", name);
    if (!ip) return false;
    im.set_tex(ir_tex, nullptr);
    im.set_mem(ir_gfx_mem, nullptr);
    const bool fp = m.stage == Stage::kFragment;
    const std::vector<int> vslots = fp ? std::vector<int>() : vp_input_slots(m, prog);
    Rng rng{0x9e3779b97f4a7c15ull ^ uint64_t(std::strlen(name)) * 0x100000001b3ull};
    bool ok = true;
    for (unsigned trial = 0; trial < trials && ok; ++trial) {
        Inputs in;
        gen(rng, m, in);
        if (trial & 1) in.frag_y_scale = -1, in.frag_y_off = 480, in.pc_scale = -1, in.pc_off = 1;
        sim::Machine sm;
        sm.fragment = fp;
        sm.fallthrough_first = (trial >> 1) & 1;
        sm.tex = hw_tex, sm.tex_user = const_cast<Module*>(&m);
        sm.alloc_temp = prog.alloc_temp, sm.local_bytes = prog.local_bytes;
        sm.cbuf[0].assign(256, 0);
        const float c0[8] = {640, 480, 1.0f / 640, 1.0f / 480, in.frag_y_scale, in.frag_y_off, in.pc_scale, in.pc_off};
        std::memcpy(sm.cbuf[0].data(), c0, sizeof(c0));
        ms_cbuf(sm.cbuf[0]);
        for (size_t b = 0; b < m.cbufs.size(); ++b) {
            const auto& cb = m.cbufs[b];
            std::vector<uint8_t> bytes(cb.vec4s * 16);
            if (cbufs && cbufs[b].size()) std::memcpy(bytes.data(), cbufs[b].data(), std::min(bytes.size(), cbufs[b].size()));
            sm.cbuf[cb.binding + 1] = bytes;
            im.set_cbuf(cb.binding, bytes.data(), bytes.size());
        }
        const unsigned umask = prog.interp_ctrl >> 24;
        for (size_t i = 0; i < m.inputs.size(); ++i) {
            const ir::Io& io = m.inputs[i];
            const G80Io* g = nullptr;
            for (const G80Io& x : prog.inputs)
                if (x.ir_index == i) g = &x;
            for (unsigned c = 0; c < 4; ++c)
                for (unsigned l = 0; l < 4; ++l) {
                    uint32_t v = in.v[(i * 4 + c) * 4 + l];
                    uint32_t hw = v;
                    if (!fp) {
                        if (vslots[i * 4 + c] >= 0) sm.attr_in[l][vslots[i * 4 + c]] = hw;
                    } else if (io.sem == Sem::kFragCoord) {
                        if (c == 3) v = hw = U(in.inv_w[l]);
                        if (c == 1) v = U(F(hw) * in.frag_y_scale + in.frag_y_off);
                        if ((umask >> c) & 1) sm.vin[l][popc(umask & ((1u << c) - 1))] = hw;
                    } else if (io.sem == Sem::kFrontFace) {
                        if (c == 0) sm.vin[l][0xff] = hw;
                    } else {
                        if (io.sem == Sem::kPointCoord && c == 1) v = U(F(hw) * in.pc_scale + in.pc_off);
                        if (g && !g->flat && !g->linear) {
                            hw = U(F(v) * in.inv_w[l]);
                            v = U(F(hw) * (1.0f / in.inv_w[l]));
                        }
                        if (g && ((g->mask >> c) & 1)) sm.vin[l][g->slot + popc(g->mask & ((1u << c) - 1))] = hw;
                    }
                    im.in(uint32_t(i))->v[c][l] = v;
                }
        }
        if (fp && (umask & 8))
            for (unsigned l = 0; l < 4; ++l) sm.vin[l][popc(umask & 7)] = U(in.inv_w[l]);
        const uint32_t done = im.run(o.lanes, fp);
        if (!sm.run(prog.code.begin(), prog.code.size(), o.lanes)) {
            CHECK(false, "%s: sim error: %s at %04x: %016llx", name, sm.error, sm.last_pc, (unsigned long long)sm.last);
            ok = false;
            break;
        }
        const uint32_t hw_done = o.lanes & ~sm.killed;
        CHECK(done == hw_done, "%s trial %u: completed lanes ir %x hw %x", name, trial, done, hw_done);
        for (size_t oi = 0; oi < m.outputs.size(); ++oi) {
            const ir::Io& io = m.outputs[oi];
            const unsigned ncomp = (io.sem == Sem::kDepth || io.sem == Sem::kPointSize || io.sem == Sem::kFog) ? 1 : 4;
            for (unsigned c = 0; c < ncomp; ++c) {
                bool written = false;
                for (const auto& ins : m.code) written |= ins.dst.file == File::kOutput && ins.dst.index == oi && ((ins.dst.mask >> c) & 1);
                if (!written) continue;
                for (unsigned l = 0; l < 4; ++l) {
                    if (!((done >> l) & 1)) continue;
                    const uint32_t want = im.out(uint32_t(oi))->v[c][l];
                    if (expect && fp && io.sem == Sem::kColor && io.index == 0 && !close_bits(want, U(expect[c]), o.rel, false)) {
                        CHECK(false, "%s: ir out.%c = %g, expected %g", name, "xyzw"[c], double(F(want)), double(expect[c]));
                        ok = false;
                    }
                    uint32_t got;
                    if (fp) {
                        got = sm.r[l][io.sem == Sem::kDepth ? prog.result_count - 1 : 4u * io.index + c];
                    } else {
                        const G80Io& g = prog.outputs[oi];
                        CHECK((g.mask >> c) & 1, "%s: written output %zu.%c has no result slot", name, oi, "xyzw"[c]);
                        got = sm.out[l][g.slot + popc(g.mask & ((1u << c) - 1))];
                    }
                    if (!close_bits(want, got, o.rel, o.exact)) {
                        CHECK(false, "%s trial %u: out %zu.%c lane %u: ir %08x (%g) hw %08x (%g)", name, trial, oi, "xyzw"[c], l,
                              want, double(F(want)), got, double(F(got)));
                        if (ok && std::getenv("G80_TRACE"))
                            for (size_t i = 0; i < m.inputs.size(); ++i)
                                std::printf("    in %zu lane %u: %08x %08x %08x %08x\n", i, l, im.in(uint32_t(i))->v[0][l],
                                            im.in(uint32_t(i))->v[1][l], im.in(uint32_t(i))->v[2][l], im.in(uint32_t(i))->v[3][l]);
                        ok = false;
                    }
                    if (fp && io.sem == Sem::kColor && io.index == 0 && o.cg.color0_broadcast)
                        for (unsigned t = 1; t < o.cg.targets; ++t)
                            CHECK(sm.r[l][4 * t + c] == got, "%s: colour 0 broadcast to target %u", name, t);
                }
            }
        }
    }
    if (!o.quiet)
        std::printf("  %-26s insns %4u gprs %2u local %4u spills %u%s\n", name, prog.insns, prog.alloc_temp, prog.local_bytes,
                    prog.spills, ok ? "" : "  MISMATCH");
    ir::interp::destroy(ip);
    if (out_prog) *out_prog = static_cast<G80Program&&>(prog);
    return ok;
}

#include "../glsl-test/glsl_cases.h"

// --- IR construction helpers ---
static ir::Src imm4(Module& m, float x, float y, float z, float w) { return ir::msrc(m.imm_f(x, y, z, w)); }
static ir::Src immu(Module& m, uint32_t x, uint32_t y, uint32_t z, uint32_t w) { return ir::msrc(m.imm_u(x, y, z, w)); }
static ir::Src rep(ir::Src s, uint8_t c) { return ir::swizzled(s, ir::swz_rep(c)); }
static ir::Dst sat(ir::Dst d) { d.sat = true; return d; }
static ir::Src osrc(uint32_t o, uint8_t swz = ir::kSwzId) { return ir::Src{File::kOutput, swz, false, false, 0, 0, o, ir::kNoRel}; }

static Module vp_transform() {
    Module m;
    m.stage = Stage::kVertex;
    const uint32_t pos = m.input(Sem::kGeneric, 0), col = m.input(Sem::kGeneric, 3), tc = m.input(Sem::kGeneric, 1);
    const uint32_t vid = m.input(Sem::kVertexId);
    const uint32_t opos = m.output(Sem::kPosition), ocol = m.output(Sem::kColor), otc = m.output(Sem::kTexCoord, 2);
    const uint32_t ofog = m.output(Sem::kFog, 0, 1), ops = m.output(Sem::kPointSize, 0, 1), ocl = m.output(Sem::kClipDist);
    const uint32_t ogen = m.output(Sem::kGeneric, 5);
    m.cbuf(0, 8);
    const uint32_t t = m.temp(2);
    for (uint8_t r = 0; r < 4; ++r) m.emit(Op::kDp4, ir::rdst(t, uint8_t(1u << r)), ir::isrc(pos), ir::csrc(0, r));
    m.emit(Op::kMov, ir::odst(opos), ir::rsrc(t));
    m.emit(Op::kMov, sat(ir::odst(ocol)), ir::isrc(col, ir::swz(2, 1, 0, 3)));
    m.emit(Op::kMad, ir::odst(otc, 0x3), ir::isrc(tc), ir::csrc(0, 4), ir::csrc(0, 5));
    m.emit(Op::kMov, ir::odst(otc, 0xc), imm4(m, 0, 0, 0, 1));
    m.emit(Op::kMov, ir::odst(ofog, 1), ir::abs(rep(ir::rsrc(t), 2)));
    m.emit(Op::kMul, ir::odst(ops, 1), rep(ir::csrc(0, 6), 0), imm4(m, 3.3f, 0, 0, 0));
    m.emit(Op::kDp4, ir::odst(ocl, 0x3), ir::rsrc(t), ir::csrc(0, 7));
    m.emit(Op::kI2F, ir::rdst(t + 1, 1), ir::isrc(vid));
    m.emit(Op::kMov, ir::odst(ogen), rep(ir::rsrc(t + 1), 0));
    return m;
}

static Module vp_lighting() {
    Module m;
    m.stage = Stage::kVertex;
    const uint32_t nrm = m.input(Sem::kGeneric, 2), pos = m.input(Sem::kGeneric, 0), inst = m.input(Sem::kInstanceId);
    const uint32_t ocol = m.output(Sem::kColor), ocol1 = m.output(Sem::kColor, 1), opos = m.output(Sem::kPosition);
    const uint32_t oinst = m.output(Sem::kGeneric, 1);
    m.cbuf(1, 4);
    const uint32_t n = m.temp(), l = m.temp(), d = m.temp(), s = m.temp();
    m.emit(Op::kDp3, ir::rdst(n, 1), ir::isrc(nrm), ir::isrc(nrm));
    m.emit(Op::kRsq, ir::rdst(n, 1), rep(ir::rsrc(n), 0));
    m.emit(Op::kMul, ir::rdst(n, 7), ir::isrc(nrm), rep(ir::rsrc(n), 0));
    m.emit(Op::kDp3, ir::rdst(l, 1), ir::rsrc(n), ir::csrc(1, 0));
    m.emit(Op::kMax, ir::rdst(d, 1), rep(ir::rsrc(l), 0), imm4(m, 0, 0, 0, 0));
    m.emit(Op::kMax, ir::rdst(s, 1), rep(ir::rsrc(l), 0), imm4(m, 0.001f, 0, 0, 0));
    m.emit(Op::kPow, ir::rdst(s, 1), rep(ir::rsrc(s), 0), rep(ir::csrc(1, 3), 3));
    m.emit(Op::kMad, sat(ir::odst(ocol)), rep(ir::rsrc(d), 0), ir::csrc(1, 1), ir::csrc(1, 2));
    m.emit(Op::kMul, ir::odst(ocol1), rep(ir::rsrc(s), 0), ir::csrc(1, 3));
    m.emit(Op::kMov, ir::odst(opos), ir::isrc(pos));
    m.emit(Op::kU2F, ir::odst(oinst, 0x1), rep(ir::isrc(inst), 0));
    return m;
}

// Float ALU ops with modifiers, swizzles and immediates
static Module fp_alu2(unsigned which) {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t a = m.input(Sem::kGeneric, 0), b = m.input(Sem::kGeneric, 1, Interp::kNoPerspective);
    const uint32_t pa = m.input(Sem::kTexCoord, 0);
    m.cbuf(0, 2);
    uint32_t o[8];
    for (uint8_t i = 0; i < 8; ++i) o[i] = m.output(Sem::kColor, i);
    const ir::Src A = ir::isrc(a), B = ir::isrc(b, ir::swz(1, 3, 0, 2)), P = ir::abs(ir::isrc(pa));
    const ir::Src I1 = imm4(m, 0.5f, -2.0f, 1.0f / 3.0f, 1e3f);
    switch (which) {
    case 0:
        m.emit(Op::kAdd, ir::odst(o[0]), A, B);
        m.emit(Op::kAdd, ir::odst(o[1]), ir::neg(A), ir::abs(B));
        m.emit(Op::kMul, ir::odst(o[2]), ir::neg(A), I1);
        m.emit(Op::kMul, sat(ir::odst(o[3])), ir::abs(A), ir::csrc(0, 1));
        m.emit(Op::kMad, ir::odst(o[4]), A, B, I1);
        m.emit(Op::kMad, ir::odst(o[5]), ir::neg(A), ir::csrc(0, 0), ir::abs(B));
        m.emit(Op::kMad, ir::odst(o[6]), ir::abs(A), B, ir::csrc(0, 1));
        m.emit(Op::kDiv, ir::odst(o[7]), A, ir::isrc(pa));
        break;
    case 1:
        m.emit(Op::kMin, ir::odst(o[0]), A, ir::neg(B));
        m.emit(Op::kMax, sat(ir::odst(o[1])), ir::abs(A), I1);
        m.emit(Op::kDp2, ir::odst(o[2], 0x5), A, B);
        m.emit(Op::kDp3, ir::odst(o[3]), ir::neg(A), I1);
        m.emit(Op::kDp4, sat(ir::odst(o[4], 0x2)), A, ir::csrc(0, 0));
        m.emit(Op::kRcp, ir::odst(o[5]), P);
        m.emit(Op::kRsq, ir::odst(o[6]), P);
        m.emit(Op::kSqrt, ir::odst(o[7]), P);
        break;
    case 2:
        m.emit(Op::kLog2, ir::odst(o[0]), P);
        m.emit(Op::kExp2, ir::odst(o[1]), ir::neg(A));
        m.emit(Op::kPow, ir::odst(o[2]), P, B);
        m.emit(Op::kSin, ir::odst(o[3]), A);
        m.emit(Op::kCos, sat(ir::odst(o[4])), ir::neg(B));
        m.emit(Op::kFloor, ir::odst(o[5]), ir::neg(A));
        m.emit(Op::kCeil, ir::odst(o[6]), B);
        m.emit(Op::kFract, ir::odst(o[7]), ir::neg(ir::abs(A)));
        break;
    case 3:
        m.emit(Op::kTrunc, ir::odst(o[0]), A);
        m.emit(Op::kRound, ir::odst(o[1]), imm4(m, 0.5f, 1.5f, -2.5f, 2.4f));
        m.emit(Op::kRound, ir::odst(o[2]), ir::neg(B));
        m.emit(Op::kSign, ir::odst(o[3]), A);
        m.emit(Op::kSlt, ir::odst(o[4]), A, B);
        m.emit(Op::kSge, ir::odst(o[5]), I1, A);
        m.emit(Op::kSne, ir::odst(o[6]), A, ir::csrc(0, 0));
        m.emit(Op::kSel, ir::odst(o[7]), osrc(o[4]), ir::neg(A), B);
        break;
    default: {
        const uint32_t t = m.temp(3);
        m.emit(Op::kSeq, ir::rdst(t), A, rep(A, 0));
        m.emit(Op::kSle, ir::rdst(t + 1), B, imm4(m, 0, 0.5f, -1, 2));
        m.emit(Op::kSgt, ir::rdst(t + 2), ir::abs(A), ir::csrc(0, 1));
        m.emit(Op::kSel, sat(ir::odst(o[0])), ir::rsrc(t), A, I1);
        m.emit(Op::kSel, ir::odst(o[1]), ir::rsrc(t + 1), ir::csrc(0, 0), ir::neg(B));
        m.emit(Op::kSel, ir::odst(o[2]), immu(m, 0, 1, 0, 1), A, B);
        m.emit(Op::kMov, ir::odst(o[3]), ir::rsrc(t + 2));
        m.emit(Op::kMov, sat(ir::odst(o[4])), ir::neg(B));
        m.emit(Op::kMov, ir::odst(o[5]), ir::abs(ir::csrc(0, 1, ir::swz(3, 2, 1, 0))));
        m.emit(Op::kAdd, ir::odst(o[6]), I1, imm4(m, 1, 2, 3, 4));
        m.emit(Op::kMov, ir::odst(o[7]), rep(I1, 2));
        break;
    }
    }
    return m;
}

static void gen_cbuf_alu(std::vector<uint8_t>* cb) {
    const float v[8] = {0.75f, -1.25f, 2.0f, 0.1f, -0.6f, 0.3f, 1.7f, -3.0f};
    cb[0].assign(32, 0);
    std::memcpy(cb[0].data(), v, sizeof(v));
}

// Storage buffer loads in a VP or FP: byte addresses (in & 0xfc) and its neighbours, partly past the buffers
static Module gfx_sbuf_loads(Stage stage) {
    Module m;
    m.stage = stage;
    const uint32_t a = m.input(Sem::kGeneric, 0, stage == Stage::kFragment ? ir::Interp::kFlat : ir::Interp::kSmooth);
    uint32_t o[3];
    for (uint8_t i = 0; i < 3; ++i) o[i] = stage == Stage::kFragment ? m.output(Sem::kColor, i) : m.output(Sem::kGeneric, i);
    m.sbuf(0, false), m.sbuf(5, false);
    const uint32_t t = m.temp();
    m.emit(Op::kAnd, ir::rdst(t), ir::isrc(a), immu(m, 0xfc, 0x3c, 0xffc, 0x1fc));
    m.emit(Op::kLdG, ir::odst(o[0]), ir::rsrc(t, ir::swz_rep(0))).unit = 0;
    m.emit(Op::kLdG, ir::odst(o[1], 0x5), ir::rsrc(t, ir::swz_rep(1))).unit = 5;
    m.emit(Op::kLdG, ir::odst(o[2]), ir::rsrc(t, ir::swz_rep(3))).unit = 5;
    return m;
}

static Module int_ops(unsigned which) {
    Module m;
    m.stage = Stage::kVertex;
    const uint32_t a = m.input(Sem::kGeneric, 0), b = m.input(Sem::kGeneric, 1);
    uint32_t o[8];
    for (uint8_t i = 0; i < 8; ++i) o[i] = m.output(Sem::kGeneric, i);
    const ir::Src A = ir::isrc(a), B = ir::isrc(b, ir::swz(2, 0, 3, 1));
    const ir::Src K = immu(m, 7, 0xfffffff0u, 0x12345678u, 33);
    switch (which) {
    case 0:
        m.emit(Op::kIAdd, ir::odst(o[0]), A, B);
        m.emit(Op::kISub, ir::odst(o[1]), A, K);
        m.emit(Op::kIMul, ir::odst(o[2]), A, B);
        m.emit(Op::kINeg, ir::odst(o[3]), A);
        m.emit(Op::kIAbs, ir::odst(o[4]), B);
        m.emit(Op::kIMin, ir::odst(o[5]), A, B);
        m.emit(Op::kUMax, ir::odst(o[6]), A, K);
        m.emit(Op::kIMul, ir::odst(o[7]), K, A);
        break;
    case 1:
        m.emit(Op::kIDiv, ir::odst(o[0]), A, B);
        m.emit(Op::kUDiv, ir::odst(o[1]), A, B);
        m.emit(Op::kIMod, ir::odst(o[2]), A, B);
        m.emit(Op::kUMod, ir::odst(o[3]), A, B);
        m.emit(Op::kIDiv, ir::odst(o[4]), A, K);
        m.emit(Op::kUMod, ir::odst(o[5]), K, B);
        m.emit(Op::kIMax, ir::odst(o[6]), A, K);
        m.emit(Op::kUMin, ir::odst(o[7]), A, B);
        break;
    case 2:
        m.emit(Op::kShl, ir::odst(o[0]), A, B);
        m.emit(Op::kIShr, ir::odst(o[1]), A, B);
        m.emit(Op::kUShr, ir::odst(o[2]), A, K);
        m.emit(Op::kAnd, ir::odst(o[3]), A, K);
        m.emit(Op::kOr, ir::odst(o[4]), A, B);
        m.emit(Op::kXor, ir::odst(o[5]), K, B);
        m.emit(Op::kNot, ir::odst(o[6]), A);
        m.emit(Op::kShl, ir::odst(o[7]), K, A);
        break;
    case 3:
        m.emit(Op::kILt, ir::odst(o[0]), A, B);
        m.emit(Op::kIGe, ir::odst(o[1]), A, K);
        m.emit(Op::kIEq, ir::odst(o[2]), A, rep(A, 0));
        m.emit(Op::kINe, ir::odst(o[3]), K, B);
        m.emit(Op::kULt, ir::odst(o[4]), A, B);
        m.emit(Op::kUGe, ir::odst(o[5]), K, A);
        m.emit(Op::kI2F, ir::odst(o[6]), A);
        m.emit(Op::kU2F, ir::odst(o[7]), B);
        break;
    default: {
        const uint32_t t = m.temp();
        m.emit(Op::kI2F, ir::rdst(t), A);
        m.emit(Op::kMul, ir::rdst(t), ir::rsrc(t), imm4(m, 0.37f, -1.5f, 1e-3f, 3e9f));
        m.emit(Op::kF2I, ir::odst(o[0]), ir::rsrc(t));
        m.emit(Op::kF2U, ir::odst(o[1]), ir::rsrc(t));
        m.emit(Op::kF2I, ir::odst(o[2]), ir::neg(ir::rsrc(t)));
        m.emit(Op::kF2U, ir::odst(o[3]), imm4(m, -1.0f, 4294967296.0f, 65536.5f, 0.0f));
        m.emit(Op::kF2I, ir::odst(o[4]), imm4(m, 3e9f, -3e9f, 0.99f, -0.99f));
        m.emit(Op::kMov, ir::odst(o[5]), K);
        m.emit(Op::kSel, ir::odst(o[6]), A, K, B);
        m.emit(Op::kIAdd, ir::odst(o[7]), immu(m, 0x7ffff, 0xfff80000u, 0x80000, 1), A);
        break;
    }
    }
    return m;
}

static void gen_int(Rng& r, const Module& m, Inputs& in) {
    in.v.assign(m.inputs.size() * 16, 0);
    for (size_t i = 0; i < in.v.size(); ++i) {
        const uint32_t k = r.next();
        switch (k % 8) {
        case 0: in.v[i] = 0; break;
        case 1: in.v[i] = 0x80000000u; break;
        case 2: in.v[i] = 0xffffffffu; break;
        case 3: in.v[i] = r.next() % 64; break;
        case 4: in.v[i] = 0u - (r.next() % 1000); break;
        case 5: in.v[i] = U(r.f(-3e9f, 3e9f)); break; // NaN / large float bit patterns for F2I
        default: in.v[i] = r.next(); break;
        }
    }
}

// Divergent control flow: nested if/else, loops with break/continue, return and kill
// A temp rewritten in place (renamed) and last read by the IF condition: the join copy must precede the IF
static Module fp_if_renamed() {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t in = m.input(Sem::kGeneric, 0), o = m.output(Sem::kColor, 0), t = m.temp();
    m.emit(Op::kMov, ir::rdst(t), ir::isrc(in));
    m.emit(Op::kMul, ir::rdst(t, 1), ir::rsrc(t), imm4(m, 0.6f, 0.6f, 0.6f, 0.6f));
    m.emit(Op::kF2I, ir::rdst(t, 1), ir::rsrc(t));
    m.emit(Op::kIf, {}, ir::rsrc(t, ir::swz_rep(0)));
    m.emit(Op::kMov, ir::odst(o), imm4(m, 1, 2, 3, 4));
    m.emit(Op::kElse);
    m.emit(Op::kMov, ir::odst(o), imm4(m, 5, 6, 7, 8));
    m.emit(Op::kEndIf);
    return m;
}

static Module fp_flow(unsigned which) {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t a = m.input(Sem::kGeneric, 0), b = m.input(Sem::kGeneric, 1);
    const uint32_t o = m.output(Sem::kColor), o1 = m.output(Sem::kColor, 2);
    const uint32_t t = m.temp(4);
    const ir::Src A = ir::isrc(a), B = ir::isrc(b);
    m.emit(Op::kMov, ir::odst(o), imm4(m, 0, 0, 0, 0));
    m.emit(Op::kMov, ir::odst(o1), A);
    switch (which) {
    case 0: // nested if / else
        m.emit(Op::kSlt, ir::rdst(t, 1), rep(A, 0), imm4(m, 0, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t), 0));
        m.emit(Op::kAdd, ir::odst(o, 1), rep(A, 1), imm4(m, 1, 0, 0, 0));
        m.emit(Op::kSlt, ir::rdst(t, 2), rep(A, 1), imm4(m, 0, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t), 1));
        m.emit(Op::kMov, ir::odst(o, 2), imm4(m, 5, 0, 0, 0));
        m.emit(Op::kElse);
        m.emit(Op::kMul, ir::odst(o, 2), rep(B, 2), rep(A, 1));
        m.emit(Op::kEndIf);
        m.emit(Op::kElse);
        m.emit(Op::kMul, ir::odst(o, 1), rep(B, 0), imm4(m, 2, 0, 0, 0));
        m.emit(Op::kSgt, ir::rdst(t, 2), rep(B, 1), imm4(m, 0.5f, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t), 1));
        m.emit(Op::kMov, ir::odst(o, 8), imm4(m, 7, 7, 7, 7));
        m.emit(Op::kEndIf);
        m.emit(Op::kEndIf);
        m.emit(Op::kAdd, ir::odst(o, 4), osrc(o, ir::swz_rep(0)), imm4(m, 1, 1, 1, 1));
        break;
    case 1: { // loop: i < n with continue on odd values and break on threshold
        m.emit(Op::kMov, ir::rdst(t, 1), immu(m, 0, 0, 0, 0));
        m.emit(Op::kMul, ir::rdst(t + 1, 1), rep(ir::abs(A), 0), imm4(m, 4, 0, 0, 0));
        m.emit(Op::kF2I, ir::rdst(t + 1, 1), rep(ir::rsrc(t + 1), 0));
        m.emit(Op::kLoop);
        m.emit(Op::kIGe, ir::rdst(t + 2, 1), rep(ir::rsrc(t), 0), rep(ir::rsrc(t + 1), 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 2), 0));
        m.emit(Op::kBreak);
        m.emit(Op::kEndIf);
        m.emit(Op::kIAdd, ir::rdst(t, 1), rep(ir::rsrc(t), 0), immu(m, 1, 0, 0, 0));
        m.emit(Op::kAnd, ir::rdst(t + 2, 1), rep(ir::rsrc(t), 0), immu(m, 1, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 2), 0));
        m.emit(Op::kCont);
        m.emit(Op::kEndIf);
        m.emit(Op::kAdd, ir::odst(o, 1), osrc(o, ir::swz_rep(0)), rep(B, 1));
        m.emit(Op::kSgt, ir::rdst(t + 3, 1), osrc(o, ir::swz_rep(0)), imm4(m, 3, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 3), 0));
        m.emit(Op::kBreak);
        m.emit(Op::kEndIf);
        m.emit(Op::kEndLoop);
        m.emit(Op::kI2F, ir::odst(o, 2), rep(ir::rsrc(t), 0));
        break;
    }
    case 2: { // nested loops, early return and kill
        m.emit(Op::kMov, ir::rdst(t, 3), immu(m, 0, 0, 0, 0));
        m.emit(Op::kLoop);
        m.emit(Op::kUGe, ir::rdst(t + 2, 1), rep(ir::rsrc(t), 0), immu(m, 3, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 2), 0));
        m.emit(Op::kBreak);
        m.emit(Op::kEndIf);
        m.emit(Op::kMov, ir::rdst(t, 2), immu(m, 0, 0, 0, 0));
        m.emit(Op::kLoop);
        m.emit(Op::kUGe, ir::rdst(t + 2, 1), rep(ir::rsrc(t), 1), rep(ir::rsrc(t), 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 2), 0));
        m.emit(Op::kBreak);
        m.emit(Op::kEndIf);
        m.emit(Op::kAdd, ir::odst(o, 1), osrc(o, ir::swz_rep(0)), rep(A, 2));
        m.emit(Op::kIAdd, ir::rdst(t, 2), rep(ir::rsrc(t), 1), immu(m, 1, 1, 1, 1));
        m.emit(Op::kEndLoop);
        m.emit(Op::kIAdd, ir::rdst(t, 1), rep(ir::rsrc(t), 0), immu(m, 1, 0, 0, 0));
        m.emit(Op::kEndLoop);
        m.emit(Op::kSgt, ir::rdst(t + 3, 1), rep(B, 0), imm4(m, 1.2f, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 3), 0));
        m.emit(Op::kMov, ir::odst(o, 2), imm4(m, 9, 9, 9, 9));
        m.emit(Op::kRet);
        m.emit(Op::kEndIf);
        m.emit(Op::kSlt, ir::rdst(t + 3, 1), rep(B, 1), imm4(m, -1.0f, 0, 0, 0));
        m.emit(Op::kKill, {}, rep(ir::rsrc(t + 3), 0));
        m.emit(Op::kMov, ir::odst(o, 4), rep(B, 2));
        break;
    }
    case 3: { // break nested in an if inside a joined if, continue in the else arm
        m.emit(Op::kMov, ir::rdst(t, 1), immu(m, 0, 0, 0, 0));
        m.emit(Op::kLoop);
        m.emit(Op::kIAdd, ir::rdst(t, 1), rep(ir::rsrc(t), 0), immu(m, 1, 0, 0, 0));
        m.emit(Op::kSgt, ir::rdst(t + 1, 1), rep(A, 0), imm4(m, 0, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 1), 0));
        m.emit(Op::kUGe, ir::rdst(t + 2, 1), rep(ir::rsrc(t), 0), immu(m, 2, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 2), 0));
        m.emit(Op::kBreak);
        m.emit(Op::kEndIf);
        m.emit(Op::kAdd, ir::odst(o, 1), osrc(o, ir::swz_rep(0)), rep(B, 0));
        m.emit(Op::kElse);
        m.emit(Op::kUGe, ir::rdst(t + 2, 1), rep(ir::rsrc(t), 0), immu(m, 4, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 2), 0));
        m.emit(Op::kBreak);
        m.emit(Op::kElse);
        m.emit(Op::kAdd, ir::odst(o, 2), osrc(o, ir::swz_rep(1)), rep(B, 1));
        m.emit(Op::kCont);
        m.emit(Op::kEndIf);
        m.emit(Op::kEndIf);
        m.emit(Op::kAdd, ir::odst(o, 4), osrc(o, ir::swz_rep(2)), imm4(m, 0.5f, 0.5f, 0.5f, 0.5f));
        m.emit(Op::kEndLoop);
        m.emit(Op::kI2F, ir::odst(o, 8), rep(ir::rsrc(t), 0));
        break;
    }
    default: { // unconditional kill inside a branch, loop with only a break
        m.emit(Op::kSlt, ir::rdst(t, 1), rep(A, 3), imm4(m, -1.5f, 0, 0, 0));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t), 0));
        m.emit(Op::kKill);
        m.emit(Op::kEndIf);
        m.emit(Op::kMov, ir::rdst(t + 1), A);
        m.emit(Op::kLoop);
        m.emit(Op::kMul, ir::rdst(t + 1), ir::rsrc(t + 1), imm4(m, 1.5f, 1.5f, 1.5f, 1.5f));
        m.emit(Op::kSgt, ir::rdst(t + 2, 1), rep(ir::abs(ir::rsrc(t + 1)), 0), imm4(m, 5, 0, 0, 0));
        m.emit(Op::kSlt, ir::rdst(t + 2, 2), rep(ir::abs(ir::rsrc(t + 1)), 0), imm4(m, 0.05f, 0, 0, 0));
        m.emit(Op::kOr, ir::rdst(t + 2, 1), rep(ir::rsrc(t + 2), 0), rep(ir::rsrc(t + 2), 1));
        m.emit(Op::kIf, {}, rep(ir::rsrc(t + 2), 0));
        m.emit(Op::kBreak);
        m.emit(Op::kEndIf);
        m.emit(Op::kEndLoop);
        m.emit(Op::kMov, ir::odst(o), ir::rsrc(t + 1));
        break;
    }
    }
    return m;
}

// Temp arrays with relative indexing (local memory) and relative constant access
static Module vp_arrays() {
    Module m;
    m.stage = Stage::kVertex;
    const uint32_t a = m.input(Sem::kGeneric, 0), idx = m.input(Sem::kGeneric, 1);
    const uint32_t o = m.output(Sem::kGeneric, 0), o1 = m.output(Sem::kGeneric, 1), o2 = m.output(Sem::kGeneric, 2);
    m.cbuf(2, 16);
    const uint32_t arr = m.temp(8), t = m.temp(2);
    m.array(arr, 8);
    for (uint32_t k = 0; k < 8; ++k) m.emit(Op::kMul, ir::rdst(arr + k), ir::isrc(a), imm4(m, float(k), float(k) + 0.5f, -float(k), 1));
    m.emit(Op::kAnd, ir::rdst(t), ir::isrc(idx), immu(m, 7, 15, 0xffff, 3)); // .y may run out of range (8..15)
    ir::Dst d = ir::rdst(arr + 1, 0x5);
    d.rel = t, d.rel_comp = 3;
    m.emit(Op::kAdd, d, ir::isrc(a), imm4(m, 100, 100, 100, 100));
    ir::Src s = ir::rsrc(arr);
    s.rel = t, s.rel_comp = 0;
    m.emit(Op::kMov, ir::odst(o), s);
    s.rel_comp = 1;
    m.emit(Op::kAdd, ir::odst(o1), s, ir::rsrc(arr + 3));
    ir::Src c = ir::csrc(2, 4);
    c.rel = t, c.rel_comp = 2; // up to 0xffff: out of range reads 0
    m.emit(Op::kMov, ir::rdst(t + 1), c);
    c.rel_comp = 0;
    m.emit(Op::kAdd, ir::rdst(t + 1, 0x3), ir::rsrc(t + 1), c);
    m.emit(Op::kMad, ir::odst(o2), ir::rsrc(t + 1), rep(ir::rsrc(arr + 2), 1), ir::csrc(2, 0));
    return m;
}

static void gen_arrays(Rng& r, const Module& m, Inputs& in) {
    gen_default(r, m, in);
    for (unsigned c = 0; c < 4; ++c)
        for (unsigned l = 0; l < 4; ++l) in.v[(1 * 4 + c) * 4 + l] = r.next() % 64;
}

static Module fp_tex(TexTarget tt, Op op, uint8_t mask = 0xf, bool sat_ = false, Stage stage = Stage::kFragment);

// The module's texture unit moved to u (fetch bindings: u >= 16 is TIC kG80FetchTic + u - 16, TSC 0)
static Module on_unit(Module m, uint8_t u) {
    for (auto& sp : m.samplers) sp.unit = u;
    for (auto& in : m.code)
        if (ir::op_info(in.op).cls == ir::OpClass::kTex) in.unit = u;
    return m;
}

static Module fp_tex(TexTarget tt, Op op, uint8_t mask, bool sat_, Stage stage) {
    Module m;
    m.stage = stage;
    const bool fp = stage == Stage::kFragment;
    const uint32_t uv = m.input(fp ? Sem::kTexCoord : Sem::kGeneric, 0), extra = m.input(Sem::kGeneric, 4), dd = m.input(Sem::kGeneric, 5);
    const uint32_t o = m.output(fp ? Sem::kColor : Sem::kGeneric, 1);
    const uint8_t unit = 3;
    m.sampler(unit, tt);
    const uint32_t t = m.temp(4);
    const TInfo ti = tinfo(tt);
    m.emit(Op::kMov, ir::rdst(t), ir::isrc(uv));
    if (ti.array) m.emit(Op::kMul, ir::rdst(t, uint8_t(1u << ti.nc)), rep(ir::abs(ir::isrc(extra)), 0), imm4(m, 3, 3, 3, 3));
    if (ti.shadow) m.emit(Op::kMov, ir::rdst(t, uint8_t(1u << (ti.nc + ti.array))), rep(ir::isrc(extra), 1));
    if (op == Op::kTxp) m.emit(Op::kAdd, ir::rdst(t, 8), rep(ir::abs(ir::isrc(extra)), 3), imm4(m, 0.5f, 0.5f, 0.5f, 0.5f));
    if (op == Op::kTxf) {
        m.emit(Op::kMul, ir::rdst(t), ir::isrc(uv), imm4(m, 8, 8, 2, 4));
        m.emit(Op::kF2I, ir::rdst(t), ir::rsrc(t));
        m.emit(Op::kAnd, ir::rdst(t + 1), ir::rsrc(t), immu(m, 3, 0, 0, 0));
        if (ti.array) m.emit(Op::kAnd, ir::rdst(t, uint8_t(1u << ti.nc)), ir::rsrc(t), immu(m, 3, 3, 3, 3));
    }
    ir::Dst d = ir::odst(o, mask);
    d.sat = sat_;
    ir::Inst* in = nullptr;
    switch (op) {
    case Op::kTex:
    case Op::kTxp: in = &m.emit(op, d, ir::rsrc(t)); break;
    case Op::kTxb: in = &m.emit(op, d, ir::rsrc(t), rep(ir::isrc(extra), 2)); break;
    case Op::kTxl: in = &m.emit(op, d, ir::rsrc(t), rep(ir::abs(ir::isrc(extra)), 2)); break;
    case Op::kTxd: in = &m.emit(op, d, ir::rsrc(t), ir::isrc(dd), ir::isrc(dd, ir::swz(2, 3, 0, 1))); break;
    case Op::kTxf: in = &m.emit(op, d, ir::rsrc(t), rep(ir::rsrc(t + 1), 0)); break;
    case Op::kTxs:
        m.emit(Op::kAnd, ir::rdst(t + 1), ir::isrc(uv), immu(m, 3, 3, 3, 3));
        in = &m.emit(op, d, rep(ir::rsrc(t + 1), 0));
        break;
    default: break;
    }
    in->unit = unit, in->target = tt;
    return m;
}

// Implicit-lod lookup in a divergent branch with coordinates computed before it: the derivatives, and so the
// level, come from the neighbour lanes that skip the branch
static Module fp_tex_branch(Op op) {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t uv = m.input(Sem::kTexCoord, 0), sel = m.input(Sem::kGeneric, 4), o = m.output(Sem::kColor, 0);
    m.sampler(3, TexTarget::k2D);
    const uint32_t t = m.temp(2);
    m.emit(Op::kMul, ir::rdst(t), ir::isrc(uv), imm4(m, 3, 5, 1, 1));
    if (op == Op::kTxp) m.emit(Op::kAdd, ir::rdst(t, 8), rep(ir::abs(ir::isrc(uv)), 3), imm4(m, 0.5f, 0.5f, 0.5f, 0.5f));
    m.emit(Op::kSlt, ir::rdst(t + 1, 1), rep(ir::isrc(sel), 0), imm4(m, 0, 0, 0, 0));
    m.emit(Op::kIf, {}, rep(ir::rsrc(t + 1), 0));
    ir::Inst& in = op == Op::kTxb ? m.emit(op, ir::odst(o), ir::rsrc(t), imm4(m, 0.5f, 0.5f, 0.5f, 0.5f)) : m.emit(op, ir::odst(o), ir::rsrc(t));
    in.unit = 3, in.target = TexTarget::k2D;
    m.emit(Op::kElse);
    m.emit(Op::kMov, ir::odst(o), imm4(m, 0.25f, 0.5f, 0.75f, 1.0f));
    m.emit(Op::kEndIf);
    return m;
}

// Texel fetch by sample from a multisampled unit (2, 4 or 8 samples by unit), every sample index in range; with
// `txs`, the size query as well
static Module fp_txf_ms(TexTarget tt, uint8_t unit, uint8_t mask, bool txs = false) {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t uv = m.input(Sem::kTexCoord, 0), extra = m.input(Sem::kGeneric, 4);
    const uint32_t o = m.output(Sem::kColor, 1), o2 = m.output(Sem::kColor, 2);
    m.sampler(unit, tt);
    const uint32_t t = m.temp(3);
    const TInfo ti = tinfo(tt);
    m.emit(Op::kMul, ir::rdst(t), ir::isrc(uv), imm4(m, 8, 8, 2, 4));
    m.emit(Op::kF2I, ir::rdst(t), ir::rsrc(t));
    m.emit(Op::kMul, ir::rdst(t + 2), ir::isrc(extra), imm4(m, 16, 16, 16, 16));
    m.emit(Op::kF2I, ir::rdst(t + 2), ir::rsrc(t + 2));
    m.emit(Op::kAnd, ir::rdst(t + 1), ir::rsrc(t + 2), immu(m, ms_unit(unit).n - 1, 0, 0, 0));
    if (ti.array) m.emit(Op::kAnd, ir::rdst(t, uint8_t(1u << ti.nc)), ir::rsrc(t + 2, ir::swz(1, 1, 1, 1)), immu(m, 3, 3, 3, 3));
    ir::Inst& f = m.emit(Op::kTxf, ir::odst(o, mask), ir::rsrc(t), rep(ir::rsrc(t + 1), 0));
    f.unit = unit, f.target = tt;
    if (txs) {
        ir::Inst& q = m.emit(Op::kTxs, ir::odst(o2, 0x7), rep(ir::rsrc(t + 1, ir::swz(1, 1, 1, 1)), 0));
        q.unit = unit, q.target = tt;
    }
    return m;
}

// `n` texture results live at once: few registers spill the lookup tuples
static Module fp_tex_pressure(unsigned n) {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t uv = m.input(Sem::kTexCoord, 0), o = m.output(Sem::kColor, 1);
    const uint8_t unit = 3;
    m.sampler(unit, TexTarget::k2D);
    const uint32_t c = m.temp(1), t = m.temp(n), acc = m.temp(1);
    for (unsigned k = 0; k < n; ++k) {
        m.emit(Op::kAdd, ir::rdst(c), ir::isrc(uv), imm4(m, 0.03f * float(k), 0.05f * float(k), 0, 0));
        ir::Inst& in = m.emit(Op::kTex, ir::rdst(t + k), ir::rsrc(c));
        in.unit = unit, in.target = TexTarget::k2D;
    }
    m.emit(Op::kMov, ir::rdst(acc), ir::rsrc(t + n - 1));
    for (unsigned k = 0; k + 1 < n; ++k)
        m.emit(Op::kMad, ir::rdst(acc), ir::rsrc(acc), imm4(m, 0.5f, 0.5f, 0.5f, 0.5f), ir::rsrc(t + (k * 5 + 1) % n));
    m.emit(Op::kMov, ir::odst(o), ir::rsrc(acc));
    return m;
}

// Explicit derivatives in a loop that lanes leave at different iterations: lanes that broke out hold a value
// defined after the lookup in the loop body while the others run the next lookup
static Module fp_txd_divergent() {
    Module m = fp_tex(TexTarget::kCube, Op::kTxd, 0xf);
    ir::Inst txd = m.code.back();
    m.code.pop();
    const uint32_t t = m.temp(8), o = txd.dst.index;
    m.emit(Op::kMul, ir::rdst(t, 1), rep(ir::abs(ir::isrc(1)), 3), imm4(m, 3, 0, 0, 0));
    m.emit(Op::kF2I, ir::rdst(t, 1), rep(ir::rsrc(t), 0));
    m.emit(Op::kMov, ir::rdst(t, 2), immu(m, 0, 0, 0, 0));
    m.emit(Op::kLoop);
    txd.dst = ir::rdst(t + 1);
    m.code.push(txd);
    for (uint32_t k = 0; k < 4; ++k) m.emit(Op::kMad, ir::rdst(t + 2 + k), ir::rsrc(t + 1), imm4(m, float(k) + 1.5f, 2, -1, 0.5f), ir::isrc(1));
    m.emit(Op::kIGe, ir::rdst(t + 6, 1), rep(ir::rsrc(t), 1), rep(ir::rsrc(t), 0));
    m.emit(Op::kIf, {}, rep(ir::rsrc(t + 6), 0));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    m.emit(Op::kIAdd, ir::rdst(t, 2), rep(ir::rsrc(t), 1), immu(m, 1, 1, 1, 1));
    m.emit(Op::kEndLoop);
    m.emit(Op::kAdd, ir::rdst(t + 7), ir::rsrc(t + 2), ir::rsrc(t + 3));
    m.emit(Op::kMad, ir::odst(o), ir::rsrc(t + 4), ir::rsrc(t + 5), ir::rsrc(t + 7));
    return m;
}

static void gen_tex(Rng& r, const Module& m, Inputs& in) {
    gen_default(r, m, in);
    for (unsigned c = 0; c < 4; ++c)
        for (unsigned l = 0; l < 4; ++l) {
            in.v[(0 * 4 + c) * 4 + l] = U(r.f(0.1f, 1.0f) * ((r.next() & 1) ? 1.0f : -1.0f)); // away from 0 (cube)
            in.v[(1 * 4 + c) * 4 + l] = U(r.f(0.0f, 1.2f));
        }
}

// Lod / bias equal on some quad lanes only: exercises the per-value lowering groups
static void gen_tex_groups(Rng& r, const Module& m, Inputs& in) {
    gen_tex(r, m, in);
    const float v[2] = {r.f(0, 1.2f), r.f(0, 1.2f)};
    const unsigned pat = r.next();
    for (unsigned l = 0; l < 4; ++l) in.v[(1 * 4 + 2) * 4 + l] = U(v[(pat >> l) & 1]);
}

static Module fp_misc() {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t fc = m.input(Sem::kFragCoord), ff = m.input(Sem::kFrontFace, 0, Interp::kSmooth, 1);
    const uint32_t pc = m.input(Sem::kPointCoord, 0, Interp::kSmooth, 3);
    const uint32_t fl = m.input(Sem::kGeneric, 7, Interp::kFlat), np = m.input(Sem::kTexCoord, 3, Interp::kNoPerspective);
    const uint32_t cen = m.input(Sem::kColor, 1);
    m.inputs[cen].centroid = true;
    const uint32_t fog = m.input(Sem::kFog, 0, Interp::kSmooth, 1);
    const uint32_t o0 = m.output(Sem::kColor, 0), o3 = m.output(Sem::kColor, 3), od = m.output(Sem::kDepth, 0, 1);
    const uint32_t t = m.temp(2);
    m.emit(Op::kMov, ir::odst(o0), ir::isrc(fc));
    m.emit(Op::kSel, ir::rdst(t), rep(ir::isrc(ff), 0), ir::isrc(pc, ir::swz(0, 1, 0, 1)), ir::isrc(fl));
    m.emit(Op::kAdd, ir::odst(o3), ir::rsrc(t), ir::isrc(np));
    m.emit(Op::kMad, ir::odst(o3, 0x8), ir::isrc(cen), rep(ir::isrc(fog), 0), ir::isrc(fl));
    m.emit(Op::kDdx, ir::rdst(t + 1, 0x3), ir::isrc(np, ir::swz(0, 1, 0, 1)));
    m.emit(Op::kMul, ir::rdst(t + 1, 0x3), ir::rsrc(t + 1), ir::isrc(np));
    m.emit(Op::kDdy, ir::rdst(t + 1, 0x4), rep(ir::rsrc(t + 1), 0));
    m.emit(Op::kAdd, sat(ir::odst(od, 1)), rep(ir::rsrc(t + 1), 2), rep(ir::isrc(fc), 2));
    return m;
}

static void gen_misc(Rng& r, const Module& m, Inputs& in) {
    gen_default(r, m, in);
    for (unsigned l = 0; l < 4; ++l) { // quad layout: lane = x + 2 y
        in.v[(0 * 4 + 0) * 4 + l] = U(100.5f + float(l & 1));
        in.v[(0 * 4 + 1) * 4 + l] = U(50.5f + float(l >> 1));
    }
}

// gl_FragColor broadcast to several render targets
static Module fp_broadcast() {
    Module m;
    m.stage = Stage::kFragment;
    const uint32_t a = m.input(Sem::kGeneric, 0), o = m.output(Sem::kColor, 0);
    m.emit(Op::kMul, ir::odst(o), ir::isrc(a), imm4(m, 2, 3, 4, 5));
    return m;
}

// Many simultaneously live values: forces spilling with a lowered register limit
static Module vp_pressure(unsigned live) {
    Module m;
    m.stage = Stage::kVertex;
    const uint32_t a = m.input(Sem::kGeneric, 0), o = m.output(Sem::kGeneric, 0);
    const uint32_t t = m.temp(live + 1);
    for (uint32_t k = 0; k < live; ++k) m.emit(Op::kMad, ir::rdst(t + k), ir::isrc(a), imm4(m, float(k), 1, 2, 3), rep(ir::isrc(a), k & 3));
    m.emit(Op::kMov, ir::rdst(t + live), imm4(m, 0, 0, 0, 0));
    for (uint32_t k = 0; k < live; ++k)
        m.emit(Op::kMad, ir::rdst(t + live), ir::rsrc(t + k), ir::rsrc(t + (k * 7 + 3) % live), ir::rsrc(t + live));
    m.emit(Op::kMov, ir::odst(o), ir::rsrc(t + live));
    return m;
}

// Random structured programs: float data flow into outputs, control flow from inputs and integer counters only
struct RandProg {
    Module m;
    Rng r;
    uint32_t in0 = 0, in1 = 0, t0 = 0, nt = 0, cnt0 = 0, depth = 0, ncnt = 0;
    ir::Src fsrc() {
        const uint32_t k = r.next() % 8;
        ir::Src s = k < 5 ? ir::rsrc(t0 + r.next() % nt) : k < 7 ? ir::isrc(k == 5 ? in0 : in1)
                                                                 : imm4(m, r.f(-2, 2), r.f(-2, 2), 0.5f, -1.25f);
        s.swizzle = uint8_t(r.next());
        if (r.next() % 4 == 0) s.neg = true;
        if (r.next() % 6 == 0) s.abs = true;
        return s;
    }
    ir::Dst fdst() {
        ir::Dst d = ir::rdst(t0 + r.next() % nt, uint8_t(1 + r.next() % 15));
        d.sat = r.next() % 8 == 0;
        return d;
    }
    void ops(unsigned n) {
        static const Op kOps[] = {Op::kAdd, Op::kMul, Op::kMin, Op::kMax, Op::kMov, Op::kFloor, Op::kDp3, Op::kSel};
        for (unsigned i = 0; i < n; ++i) {
            const Op op = kOps[r.next() % 8];
            if (op == Op::kSel) {
                ir::Src c = ir::isrc(in1, uint8_t(r.next()));
                m.emit(op, fdst(), c, fsrc(), fsrc());
            } else if (ir::op_info(op).srcs == 1) {
                m.emit(op, fdst(), fsrc());
            } else {
                m.emit(op, fdst(), fsrc(), fsrc());
            }
        }
    }
    ir::Src cond() { // input sign test as an integer bool
        const uint32_t t = t0 + nt;
        m.emit(r.next() & 1 ? Op::kSlt : Op::kSge, ir::rdst(t, 1), ir::isrc(r.next() & 1 ? in0 : in1, ir::swz_rep(uint8_t(r.next() % 4))),
               imm4(m, r.f(-1, 1), 0, 0, 0));
        return ir::rsrc(t, ir::swz_rep(0));
    }
    void block(unsigned budget) {
        while (budget > 0) {
            const uint32_t k = r.next() % 10;
            if (k < 5 || depth >= 3 || (k >= 8 && ncnt >= 32)) {
                ops(1 + r.next() % 3);
                budget = budget > 3 ? budget - 3 : 0;
            } else if (k < 8) {
                ++depth;
                m.emit(Op::kIf, {}, cond());
                block(budget / 2);
                if (r.next() & 1) {
                    m.emit(Op::kElse);
                    block(budget / 3);
                }
                m.emit(Op::kEndIf);
                --depth, budget /= 2;
            } else {
                const uint32_t c = cnt0 + ncnt++;
                const uint32_t lim = 1 + r.next() % 3;
                m.emit(Op::kMov, ir::rdst(c, 1), immu(m, 0, 0, 0, 0));
                ++depth;
                m.emit(Op::kLoop);
                m.emit(Op::kIGe, ir::rdst(c, 2), ir::rsrc(c, ir::swz_rep(0)), immu(m, lim, lim, lim, lim));
                m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(1)));
                m.emit(Op::kBreak);
                m.emit(Op::kEndIf);
                m.emit(Op::kIAdd, ir::rdst(c, 1), ir::rsrc(c, ir::swz_rep(0)), immu(m, 1, 1, 1, 1));
                block(budget / 2);
                if (r.next() % 3 == 0) {
                    m.emit(Op::kIf, {}, cond());
                    m.emit(r.next() & 1 ? Op::kCont : Op::kBreak);
                    m.emit(Op::kEndIf);
                    block(budget / 4);
                }
                m.emit(Op::kEndLoop);
                --depth, budget /= 2;
            }
        }
    }
    Module build(uint64_t seed, bool fp) {
        r.s = seed;
        m.stage = fp ? Stage::kFragment : Stage::kVertex;
        in0 = m.input(Sem::kGeneric, 0), in1 = m.input(Sem::kGeneric, 1);
        nt = 4 + r.next() % 20;
        t0 = m.temp(nt + 1);
        cnt0 = m.temp(32);
        for (uint32_t k = 0; k < nt; ++k) m.emit(Op::kMul, ir::rdst(t0 + k), ir::isrc(k & 1 ? in1 : in0), imm4(m, r.f(-2, 2), 1, -1, 0.5f));
        block(20 + r.next() % 60);
        const uint32_t no = 1 + r.next() % 3;
        for (uint32_t k = 0; k < no; ++k) {
            const uint32_t o = m.output(fp ? Sem::kColor : Sem::kGeneric, uint8_t(k));
            m.emit(Op::kMov, ir::odst(o), ir::rsrc(t0 + r.next() % nt, uint8_t(r.next())));
        }
        return static_cast<Module&&>(m);
    }
};

static void random_programs(unsigned count) {
    unsigned bad = 0, total_insns = 0, spills = 0;
    for (unsigned i = 0; i < count; ++i) {
        RandProg g;
        const Module m = g.build(0x1234567ull + i * 0x9e3779b97f4a7c15ull, i & 1);
        const uint32_t limits[2] = {63u, 9u};
        for (uint32_t gp : limits) {
            RunOpts o;
            o.cg.max_gprs = gp;
            o.cg.max_local_bytes = 0x10000;
            o.quiet = true;
            o.rel = 1e-5f;
            char n[48];
            std::snprintf(n, sizeof(n), "random%u_g%u", i, gp);
            G80Program p;
            if (!diff_run(n, m, gen_default, 4, o, nullptr, &p)) ++bad;
            total_insns += p.insns, spills += p.spills;
        }
    }
    std::printf("  %u random programs x 2 register limits: %u failing, %u instructions, %u spilled values\n", count, bad,
                total_insns, spills);
}

static bool compiles(const Module& m, const char** err, G80Options o = G80Options{}) {
    G80Program p;
    return g80_compile(m, o, p, err);
}

// --- program state, contract and refusal checks ---
static void api_checks() {
    G80Program p;
    const char* err = nullptr;
    Module vp = vp_transform();
    CHECK(g80_compile(vp, G80Options{}, p, &err), "vp compile: %s", err);
    // generic 0 xyzw, 1 xy, 3 xyzw; vertex id after them with VERTEX_ID | DRAW_ARRAYS_ADD_START
    CHECK(p.attr_en[0] == (0xfu | 0x3u << 4 | 0xfu << 12) && p.attr_en[1] == 0 && p.builtin_en == 0x1001 && p.vertex_id,
          "vp inputs %08x %08x %x", p.attr_en[0], p.attr_en[1], p.builtin_en);
    // position 4, colour 4, texcoord 4, fog 1, point size 1, clip 2, generic 4
    CHECK(p.result_count == 20 && p.outputs[0].slot == 0 && p.outputs[0].mask == 0xf && p.point_size && p.clip_mask == 0x3,
          "vp outputs: count %u", p.result_count);
    CHECK(p.outputs[1].slot == 4 && p.outputs[2].slot == 8 && p.outputs[3].slot == 12 && p.outputs[3].mask == 1 &&
              p.outputs[6].slot == 16 && p.cbuf_mask == 0x2,
          "vp output slots");
    {
        Module none;
        none.stage = Stage::kVertex;
        none.output(Sem::kPosition);
        none.emit(Op::kMov, ir::odst(0), imm4(none, 0, 0, 0, 1));
        CHECK(g80_compile(none, G80Options{}, p, &err) && p.attr_en[0] == 0xf && p.result_count == 4, "vp without inputs enables one");
    }
    Module fp = fp_misc();
    CHECK(g80_compile(fp, G80Options{}, p, &err), "fp compile: %s", err);
    // position xyzw, then non-flat: pointcoord .xy, texcoord 3, colour 1 .w (only .w read), fog .x; flat generic 7
    CHECK((p.interp_ctrl >> 24) == 0xf && (p.interp_ctrl & 0xff) == 2 + 4 + 1 + 1 + 4 && ((p.interp_ctrl >> 16) & 0xff) == 8,
          "fp interp_ctrl %08x", p.interp_ctrl);
    CHECK(p.inputs.size() == 5 && p.inputs[0].slot == 4 && p.inputs[0].linear && p.inputs[4].flat && p.inputs[4].slot == 12,
          "fp input slots");
    CHECK(p.result_count == 17 && p.writes_depth && p.color_mask == 0x9 && p.fp_control == 0x101 && p.fp_ctrl_196c == 0x11,
          "fp outputs: count %u control %x", p.result_count, p.fp_control);
    CHECK(p.cbuf_mask == 1 && p.alloc_temp >= 17, "fp uses driver c0 for the y flip, results inside REG_ALLOC_TEMP");
    Module fk = fp_flow(2);
    CHECK(g80_compile(fk, G80Options{}, p, &err) && p.kills && (p.fp_control & 0x100000) && !p.early_depth && p.relocs.size(),
          "kill flag");
    Module va = vp_arrays();
    CHECK(g80_compile(va, G80Options{}, p, &err) && p.local_bytes == 128 && p.cbuf_mask == 0x8, "local memory %u", p.local_bytes);
    {
        G80Options o;
        o.max_local_bytes = 64;
        CHECK(!g80_compile(va, o, p, &err) && err, "local memory limit");
    }
    Module ft = fp_tex(TexTarget::k2D, Op::kTex);
    CHECK(g80_compile(ft, G80Options{}, p, &err) && p.tex_mask == 0x8, "tex mask");
    // Mul + Add contract into one MAD unless the IR marks them exact
    for (int exact = 0; exact < 2; ++exact) {
        Module m;
        m.stage = Stage::kVertex;
        const uint32_t a = m.input(Sem::kGeneric, 0), b = m.input(Sem::kGeneric, 1), c = m.input(Sem::kGeneric, 2);
        const uint32_t o = m.output(Sem::kPosition);
        const uint32_t t = m.temp(1);
        m.emit(Op::kMul, ir::rdst(t), ir::isrc(a), ir::isrc(b)).exact = exact;
        m.emit(Op::kAdd, ir::odst(o), ir::rsrc(t), ir::isrc(c)).exact = exact;
        unsigned mad = 0, mul = 0;
        if (g80_compile(m, G80Options{}, p, &err))
            for (size_t w = 0; w + 1 < p.code.size(); w += 2) {
                const uint32_t op = p.code[w] >> 28;
                mad += op == 0xe && (p.code[w] & 3) == 1, mul += op == 0xc && (p.code[w] & 3) == 1;
            }
        CHECK(exact ? mad == 0 && mul == 4 : mad == 4 && mul == 0, "mad contraction exact=%d: %u mad %u mul", exact, mad, mul);
    }
    // two indexed c[] arrays read alternately: one address register load per index
    {
        Module m;
        m.stage = Stage::kVertex;
        const uint32_t ix = m.input(Sem::kGeneric, 0);
        const uint32_t o = m.output(Sem::kPosition);
        m.cbuf(0, 16);
        const uint32_t t = m.temp(2);
        m.emit(Op::kF2I, ir::rdst(t, 0x3), ir::isrc(ix));
        gpu::shader::Src s0 = ir::csrc(0, 0), s1 = ir::csrc(0, 8);
        s0.rel = t, s0.rel_comp = 0, s1.rel = t, s1.rel_comp = 1;
        m.emit(Op::kAdd, ir::odst(o), s0, s1);
        unsigned shl_a = 0;
        if (g80_compile(m, G80Options{}, p, &err))
            for (size_t w = 0; w + 1 < p.code.size(); w += 2)
                shl_a += (p.code[w] & 0xf0000003u) == 1 && (p.code[w + 1] >> 29) == 6;
        CHECK(shl_a == 2, "address register loads for two indices: %u", shl_a);
    }

    // Relocation: every recorded word holds an absolute code address
    {
        Module f1 = fp_flow(1);
        CHECK(g80_compile(f1, G80Options{}, p, &err), "fp_flow1");
        std::vector<uint32_t> code(p.code.begin(), p.code.end());
        g80_relocate(code.data(), p.relocs.begin(), uint32_t(p.relocs.size()), 0x1240);
        unsigned bad = 0;
        for (const G80Reloc& r : p.relocs) {
            const uint32_t a0 = g80::target_of(p.code[r.word], p.code[r.word + 1]);
            const uint32_t a1 = g80::target_of(code[r.word], code[r.word + 1]);
            bad += a1 != a0 + 0x1240 || a0 % 8 || a0 / 8 > p.insns || (code[r.word] & 3) != 3;
            bad += (code[r.word] & ~(0xffffu << 11)) != (p.code[r.word] & ~(0xffffu << 11));
        }
        CHECK(!bad && p.relocs.size() >= 3, "relocations: %u bad of %zu", bad, p.relocs.size());
    }

    // Refused: unrepresentable on G80
    {
        Module bad = vp_transform();
        bad.cbuf(15, 1);
        bad.emit(Op::kMov, ir::odst(0), ir::csrc(15, 0));
        CHECK(!compiles(bad, &err) && err, "cbuf binding 15 refused");
    }
    {
        Module bad = fp_tex(TexTarget::k2D, Op::kTex);
        bad.samplers[0].unit = 16;
        for (auto& in : bad.code)
            if (in.op == Op::kTex) in.unit = 16;
        CHECK(!compiles(bad, &err) && err && std::strstr(err, "sampler"), "sampling through binding 16 refused: %s", err ? err : "");
        CHECK(!compiles(on_unit(fp_tex(TexTarget::k2D, Op::kTxf), 32), &err) && err, "unit binding 32 refused");
        CHECK(compiles(on_unit(fp_tex(TexTarget::k2D, Op::kTxf), 16), &err), "texel fetch through binding 16: %s", err ? err : "");
    }
    CHECK(!compiles(fp_tex(TexTarget::kCubeArray, Op::kTex), &err) && err, "cube array refused");
    CHECK(!compiles(fp_tex(TexTarget::kCube, Op::kTxf), &err) && err, "cube texel fetch refused");
    CHECK(!compiles(fp_tex(TexTarget::kShadowCube, Op::kTxl), &err) && err, "shadow cube lod refused (5 arguments)");
    CHECK(!compiles(fp_tex(TexTarget::kShadow2DArray, Op::kTxb), &err) && err, "shadow 2D array bias refused");
    CHECK(!compiles(fp_tex(TexTarget::k2D, Op::kTxb, 0xf, false, Stage::kVertex), &err) && err, "VP bias refused");
    CHECK(compiles(fp_tex(TexTarget::k2D, Op::kTxd, 0xf, false, Stage::kVertex), &err), "VP explicit derivatives: %s", err ? err : "");
    CHECK(!compiles(fp_tex(TexTarget::kShadow2DArray, Op::kTxd, 0xf, false, Stage::kVertex), &err) && err, "VP shadow 2D array gradients refused");
    Module none;
    none.stage = Stage::kFragment;
    CHECK(g80_compile(none, G80Options{}, p, &err) && p.result_count == 4 && p.insns >= 1, "empty fp");
}

static void nested_input_checks() {
    for (bool derivative : {false, true}) {
        Module m;
        m.stage = Stage::kFragment;
        const uint32_t in = m.input(Sem::kGeneric, 0), out = m.output(Sem::kColor, 0);
        m.emit(Op::kIf, {}, rep(ir::csrc(0, 0), 0));
        m.emit(derivative ? Op::kDdx : Op::kMov, ir::odst(out), ir::isrc(in));
        m.emit(Op::kEndIf);
        cg::Lir L;
        G80Program p;
        const char* err = cg::select(m, G80Options{}, L, p);
        bool branched = false;
        unsigned before = 0, after = 0;
        for (const cg::LInst& i : L.code) {
            if (i.kind == cg::Kind::kBra) branched = true;
            if ((g80::lo(i.bits) >> 28) == 8 && (g80::hi(i.bits) & 0x20000))
                ++(branched ? after : before);
        }
        CHECK(!err && branched && before == (derivative ? 4u : 0u) && after == (derivative ? 0u : 4u),
              "nested input placement derivative=%d before=%u after=%u", derivative, before, after);
    }
}

static void early_tex_checks() {
    using namespace g80;
    auto check = [](unsigned hazard, const char* name) {
        cg::Lir L;
        const uint32_t src = L.vreg(), dst = L.vreg(), coord = L.vreg(), tuple = L.vreg(4);
        auto& mul = L.put(fmul(0, 0, R(0), false));
        mul.defs = 1;
        mul.slot[0].v = hazard == 3 ? tuple : dst;
        mul.slot[1].v = hazard == 2 ? tuple : src;
        mul.slot[2].v = src;
        if (hazard == 4) mul.bits = cwrite(mul.bits, 0);
        if (hazard == 5) L.place(L.label());
        auto& mov = L.put(g80::mov(0, 0));
        mov.defs = 1;
        mov.partial = true;
        mov.slot[0].v = tuple;
        mov.slot[1].v = hazard == 1 ? dst : coord;
        auto& fetch = L.put(tex(0, kTexAuto, 0, 2, 15, false));
        fetch.defs = 1;
        fetch.partial = true;
        fetch.slot[0].v = tuple;
        cg::early_tex(L);
        CHECK(L.code[hazard ? 0 : 2].slot[1].v == (hazard == 2 ? tuple : src) &&
              L.code[hazard ? L.code.size() - 1 : 1].bits == tex(0, kTexAuto, 0, 2, 15, false),
              "early_tex %s", name);
    };
    check(0, "independent");
    check(1, "coordinate reads product");
    check(2, "product reads old tuple");
    check(3, "overlapping writes");
    check(4, "condition write");
    check(5, "block boundary");
}

// RA invariants on LIR: tuple alignment and no overlapping registers for simultaneously live values
static void ra_checks(const Module& m, const char* name, uint32_t max_gprs) {
    G80Options o;
    o.max_gprs = max_gprs;
    cg::Lir L;
    G80Program p;
    const char* e = cg::select(m, o, L, p);
    gpu::Vec<uint8_t> phys;
    uint32_t gprs = 0, spills = 0;
    if (!e) e = cg::allocate(L, max_gprs, phys, gprs, spills);
    CHECK(!e, "%s: %s", name, e ? e : "");
    if (e) return;
    const size_t n = L.code.size(), nv = L.vregs.size();
    std::vector<uint32_t> lab(L.labels, 0);
    for (size_t i = 0; i < n; ++i)
        if (L.code[i].kind == cg::Kind::kLabel) lab[L.code[i].target] = uint32_t(i);
    std::vector<std::vector<bool>> live_in(n + 1, std::vector<bool>(nv, false));
    auto succs = [&](size_t i, size_t* s) -> unsigned {
        const cg::LInst& in = L.code[i];
        unsigned k = 0;
        switch (in.kind) {
        case cg::Kind::kBra:
        case cg::Kind::kBrk:
            s[k++] = lab[in.target];
            if (in.predicated()) s[k++] = i + 1;
            break;
        case cg::Kind::kExit: break;
        default: s[k++] = i + 1; break;
        }
        return k;
    };
    for (bool ch = true; ch;) {
        ch = false;
        for (size_t i = n; i-- > 0;) {
            const cg::LInst& in = L.code[i];
            std::vector<bool> out(nv, false);
            size_t s[2];
            for (unsigned k = 0, c = succs(i, s); k < c; ++k)
                if (s[k] < n)
                    for (size_t v = 0; v < nv; ++v) out[v] = out[v] || live_in[s[k]][v];
            for (unsigned sl = 0; sl < cg::kSlots; ++sl)
                if (in.slot[sl].v != cg::kNoV && ((in.defs >> sl) & 1) && !in.partial && !in.predicated()) out[in.slot[sl].v] = false;
            for (unsigned sl = 0; sl < cg::kSlots; ++sl)
                if (in.slot[sl].v != cg::kNoV && (!((in.defs >> sl) & 1) || in.partial || in.predicated())) out[in.slot[sl].v] = true;
            for (uint32_t k = 0; k < in.imp_n; ++k) out[L.imp[in.imp_off + k]] = true;
            if (out != live_in[i]) live_in[i] = out, ch = true;
        }
    }
    unsigned bad = 0;
    for (size_t v = 0; v < nv; ++v) {
        const uint32_t sz = L.vregs[v].size;
        if (sz > 1 && phys[v] % (sz > 2 ? 4 : sz)) ++bad;
    }
    CHECK(!bad, "%s: %u unaligned tuples", name, bad);
    unsigned conflicts = 0;
    for (size_t i = 0; i < n; ++i) {
        const cg::LInst& in = L.code[i];
        std::vector<bool> after(nv, false);
        size_t s[2];
        for (unsigned k = 0, c = succs(i, s); k < c; ++k)
            if (s[k] < n)
                for (size_t v = 0; v < nv; ++v) after[v] = after[v] || live_in[s[k]][v];
        for (unsigned sl = 0; sl < cg::kSlots; ++sl)
            if (in.slot[sl].v != cg::kNoV && ((in.defs >> sl) & 1)) after[in.slot[sl].v] = true;
        uint64_t used = 0;
        for (size_t v = 0; v < nv; ++v) {
            if (!after[v]) continue;
            uint64_t mk = 0;
            for (uint32_t k = 0; k < L.vregs[v].size; ++k) mk |= 1ull << (phys[v] + k);
            if (used & mk) ++conflicts;
            used |= mk;
        }
    }
    CHECK(!conflicts, "%s: %u register conflicts", name, conflicts);
    std::printf("  ra %-23s vregs %5zu insts %5zu gprs %2u spills %u\n", name, nv, n, gprs, spills);
}

// GLSL fragment shaders through the frontend, the G80 compiler and the simulator; colour 0 must equal expect
static void glsl_fp(const char* name, const char* fs, std::initializer_list<float> expect) {
    namespace sl = gpu::shader::glsl;
    static const char kVs[] = "void main() { gl_Position = gl_Vertex; }\n";
    sl::Options so;
    sl::Shader a, b;
    sl::Program p;
    const bool ok = sl::compile(Stage::kVertex, kVs, sizeof(kVs) - 1, so, a) &&
                    sl::compile(Stage::kFragment, fs, std::strlen(fs), so, b) && sl::link(a, b, nullptr, 0, p);
    CHECK(ok, "%s: GLSL build failed: %s%s%s", name, b.log.size() ? b.log.data() : "", p.log.size() ? p.log.data() : "", "");
    if (!ok) return;
    float e[4];
    std::copy(expect.begin(), expect.end(), e);
    std::vector<uint8_t> cb[16];
    cb[0].assign(p.defaults[1].size() * 4, 0);
    if (p.defaults[1].size()) std::memcpy(cb[0].data(), p.defaults[1].data(), cb[0].size());
    RunOpts o;
    diff_run(name, p.fs, gen_default, 2, o, cb, nullptr, e);
}

// GLSL 3.30 core (GL 3.3) builtins through the frontend and the G80 compiler: uniforms keep the frontend from
// folding, colour 0 must equal expect
static void glsl330_fp(const char* name, const char* body, std::initializer_list<float> expect) {
    namespace sl = gpu::shader::glsl;
    static const char kVs[] = "#version 330\nin vec4 p; void main() { gl_Position = p; }\n";
    std::string fs = std::string("#version 330\nout vec4 o;\nuniform float a = 0.25, b = -1.75, c = 2.5;\n"
                                 "uniform int ia = -7, ib = 3; uniform uint ua = 0xf0000001u, ub = 5u;\n") + body;
    sl::Options so;
    so.max_version = 330, so.compat = false;
    sl::Shader va, fa;
    sl::Program p;
    const bool ok = sl::compile(Stage::kVertex, kVs, sizeof(kVs) - 1, so, va) &&
                    sl::compile(Stage::kFragment, fs.data(), fs.size(), so, fa) && sl::link(va, fa, nullptr, 0, p);
    CHECK(ok, "%s: GLSL build failed: %s%s", name, fa.log.size() ? fa.log.data() : "", p.log.size() ? p.log.data() : "");
    if (!ok) return;
    float e[4];
    std::copy(expect.begin(), expect.end(), e);
    std::vector<uint8_t> cb[16];
    cb[0].assign(p.defaults[1].size() * 4, 0);
    if (p.defaults[1].size()) std::memcpy(cb[0].data(), p.defaults[1].data(), cb[0].size());
    RunOpts o;
    diff_run(name, p.fs, gen_default, 2, o, cb, nullptr, e);
}

// GLSL 3.30 programs that must build for every stage (texture functions, built-in variables, layouts)
static void glsl330_build(const char* name, const char* vs, const char* gs, const char* fs) {
    namespace sl = gpu::shader::glsl;
    sl::Options so;
    so.max_version = 330, so.compat = false, so.texture_array = so.texture_ms = so.texture_lod = so.tex_offsets = true;
    so.uniform_blocks = true, so.max_dual_source_draw_buffers = 1;
    sl::Shader a, b, c;
    sl::Program p;
    bool ok = sl::compile(Stage::kVertex, vs, std::strlen(vs), so, a) &&
              sl::compile(Stage::kFragment, fs, std::strlen(fs), so, b) &&
              (!gs || sl::compile(Stage::kGeometry, gs, std::strlen(gs), so, c)) &&
              sl::link(a, b, nullptr, 0, p, nullptr, 0, {}, gs ? &c : nullptr);
    CHECK(ok, "%s: GLSL build failed: %s%s%s%s", name, a.log.size() ? a.log.data() : "", b.log.size() ? b.log.data() : "",
          c.log.size() ? c.log.data() : "", p.log.size() ? p.log.data() : "");
    if (!ok) return;
    G80Program g;
    const char* err = nullptr;
    CHECK(g80_compile(p.vs, G80Options{}, g, &err), "%s: VP compile failed: %s", name, err ? err : "");
    CHECK(g80_compile(p.fs, G80Options{}, g, &err), "%s: FP compile failed: %s", name, err ? err : "");
    if (gs) CHECK(g80_compile(p.gs, G80Options{}, g, &err), "%s: GP compile failed: %s", name, err ? err : "");
}

static void glsl330_checks() {
    std::printf("GLSL 3.30 builtins:\n");
    glsl330_fp("330_trig", "void main() { o = vec4(sinh(a), cosh(a), tanh(a), asinh(a)); }\n",
               {0.252612f, 1.031413f, 0.244919f, 0.247466f});
    glsl330_fp("330_trig2", "void main() { o = vec4(acosh(c), atanh(a), atan(a, b) / 4.0, degrees(radians(a))); }\n",
               {1.566799f, 0.255413f, 0.749924f, 0.25f});
    glsl330_fp("330_round", "void main() { o = vec4(trunc(b), round(c + 0.125), roundEven(c), roundEven(-c)); }\n",
               {-1.0f, 3.0f, 2.0f, -2.0f});
    glsl330_fp("330_modf_sign", "void main() { float i; float f = modf(b, i); o = vec4(f, i, sign(b), float(sign(ia))); }\n",
               {-0.75f, -1.0f, -1.0f, -1.0f});
    glsl330_fp("330_int_ops", "void main() { o = vec4(float(abs(ia)), float(clamp(ia, -3, 2)), float(min(ia, ib)), float(max(ia, ib))); }\n",
               {7.0f, -3.0f, -7.0f, 3.0f});
    glsl330_fp("330_uint_ops", "void main() { o = vec4(float(min(ua, ub)), float(clamp(ub, 1u, 3u)), float(ua >> 28u), float(ua % ub)); }\n",
               {5.0f, 3.0f, 15.0f, 1.0f});
    glsl330_fp("330_bits", "void main() { o = vec4(intBitsToFloat(floatBitsToInt(a) + 0x00800000), uintBitsToFloat(floatBitsToUint(c)),\n"
               "  float(floatBitsToInt(b) < 0), float(floatBitsToUint(a) >> 23u) - 120.0); }\n", {0.5f, 2.5f, 1.0f, 5.0f});
    glsl330_fp("330_nan_inf", "void main() { float z = a - 0.25; o = vec4(float(isinf(c / z)), float(isnan(z / z)), float(isinf(c)), float(isnan(b))); }\n",
               {1.0f, 1.0f, 0.0f, 0.0f});
    glsl330_fp("330_mix_bool", "void main() { o = vec4(mix(vec2(a, b), vec2(c, 0.5), bvec2(true, false)), mix(a, c, false), mix(a, c, 0.5)); }\n",
               {2.5f, -1.75f, 0.25f, 1.375f});
    glsl330_fp("330_matrix", "void main() { mat2 m = mat2(a, b, c, 0.5); mat2 i = inverse(m);\n"
               "  o = vec4(determinant(m), i[0][0], transpose(m)[0][1], outerProduct(vec2(a, b), vec2(c, 1.0))[1][1]); }\n",
               {4.5f, 0.111111f, 2.5f, -1.75f});
    glsl330_fp("330_matrix3", "void main() { mat3 m = mat3(c, a, 0.0, b, 1.0, 0.0, 0.0, 0.0, 2.0); mat3 i = inverse(m);\n"
               "  o = vec4(determinant(m), i[0][0] * determinant(m), (m * i)[1][1], matrixCompMult(m, m)[0][0]); }\n",
               {5.875f, 2.0f, 1.0f, 6.25f});
    glsl330_fp("330_matrix4", "void main() { mat4 m = mat4(c); m[3][0] = b; mat4 i = inverse(m);\n"
               "  o = vec4(determinant(m) / 39.0625, i[0][0], i[3][0], (m * i)[3][3]); }\n", {1.0f, 0.4f, 0.28f, 1.0f});
    glsl330_fp("330_geometric", "void main() { vec3 n = normalize(vec3(a, b, c)); vec3 r = refract(vec3(0.0, -1.0, 0.0), vec3(0.0, 1.0, 0.0), 0.5);\n"
               "  o = vec4(length(n), r.y, faceforward(vec3(1.0), vec3(0.0, 0.0, b), vec3(0.0, 0.0, 1.0)).x, cross(vec3(1.0, 0.0, 0.0), vec3(0.0, a, 0.0)).z); }\n",
               {1.0f, -1.0f, 1.0f, 0.25f});
    glsl330_fp("330_relational", "void main() { bvec4 l = lessThan(ivec4(ia), ivec4(ib)); bvec2 e = equal(uvec2(ua, ub), uvec2(ub));\n"
               "  o = vec4(float(all(l)), float(any(e)), float(not(e).x), float(notEqual(vec2(a), vec2(b)).y)); }\n",
               {1.0f, 1.0f, 1.0f, 1.0f});
    glsl330_fp("330_bitops", "void main() { int x = ia ^ ib; uint y = ~ub; o = vec4(float(x), float(y >> 29u), float(ia >> 1), float(ib << 4 | 1)); }\n",
               {-6.0f, 7.0f, -4.0f, 49.0f});
    glsl330_fp("330_noise", "void main() { o = vec4(noise1(a), noise2(vec2(b)).y, noise3(c).z, noise4(a).w); }\n", {0.0f, 0.0f, 0.0f, 0.0f});

    const char* vs = "#version 330\nlayout(location = 3) in vec4 p; out vec4 v; flat out int id;\n"
                     "void main() { gl_Position = p; gl_PointSize = 2.0; gl_ClipDistance[0] = p.x; v = p; id = gl_VertexID + gl_InstanceID; }\n";
    glsl330_build("330_tex_2d",
                  vs, nullptr,
                  "#version 330\nin vec4 v; out vec4 o; uniform sampler2D s; uniform sampler2DShadow sh; uniform sampler2DRect r;\n"
                  "void main() { ivec2 sz = textureSize(s, 1); o = texture(s, v.xy) + textureOffset(s, v.xy, ivec2(-8, 7)) +\n"
                  "  textureProj(s, v.xyw) + textureLod(s, v.xy, 1.0) + textureLodOffset(s, v.xy, 0.5, ivec2(1)) +\n"
                  "  textureGrad(s, v.xy, dFdx(v.xy), dFdy(v.xy)) + textureGradOffset(s, v.xy, vec2(0.1), vec2(0.0), ivec2(2)) +\n"
                  "  textureProjLod(s, v, 0.0) + textureProjOffset(s, v.xyz, ivec2(1)) + textureProjGrad(s, v.xyz, vec2(0.0), vec2(0.0)) +\n"
                  "  textureProjLodOffset(s, v, 1.0, ivec2(-1)) + textureProjGradOffset(s, v.xyz, vec2(0.0), vec2(0.0), ivec2(3)) +\n"
                  "  texelFetch(s, ivec2(v.xy), 0) + texelFetchOffset(s, ivec2(v.xy), 0, ivec2(1)) + vec4(sz, 0.0, 0.0) +\n"
                  "  vec4(texture(sh, v.xyz), textureLod(sh, v.xyz, 0.0), textureOffset(sh, v.xyz, ivec2(1)), textureProj(sh, v)) +\n"
                  "  texture(r, v.xy) + texelFetch(r, ivec2(v.xy)) + vec4(textureSize(r), 0.0, fwidth(v.x)); }\n");
    glsl330_build("330_tex_targets", vs, nullptr,
                  "#version 330\nin vec4 v; out vec4 o; uniform sampler1D s1; uniform sampler3D s3; uniform samplerCube sc;\n"
                  "uniform sampler1DArray a1; uniform sampler2DArray a2; uniform samplerCubeShadow cs; uniform sampler2DArrayShadow a2s;\n"
                  "uniform sampler1DShadow s1s; uniform sampler1DArrayShadow a1s; uniform sampler2DRectShadow rs;\n"
                  "void main() { o = texture(s1, v.x) + texture(s3, v.xyz) + textureLod(sc, v.xyz, 0.0) + texture(a1, v.xy) +\n"
                  "  texture(a2, v.xyz) + texelFetch(a2, ivec3(v.xyz), 0) + texelFetch(s3, ivec3(v.xyz), 1) +\n"
                  "  vec4(texture(cs, v), texture(a2s, v), texture(s1s, v.xyz), texture(a1s, v.xyz)) + vec4(texture(rs, v.xyz)) +\n"
                  "  vec4(textureSize(a2, 0), textureSize(sc, 0).x) + vec4(textureSize(s3, 0), textureSize(a1, 0).y); }\n");
    glsl330_build("330_tex_int_ms_buffer", vs, nullptr,
                  "#version 330\nin vec4 v; flat in int id; layout(location = 0) out vec4 o; layout(location = 1) out ivec4 oi;\n"
                  "uniform isampler2D is; uniform usampler3D us; uniform sampler2DMS ms; uniform isampler2DMSArray msa;\n"
                  "uniform samplerBuffer sb; uniform usamplerBuffer usb; uniform usampler2DArray ua;\n"
                  "void main() { oi = texture(is, v.xy) + texelFetch(msa, ivec3(v.xyz), id) + ivec4(textureSize(ms), textureSize(msa).z, textureSize(sb));\n"
                  "  o = texelFetch(ms, ivec2(v.xy), 3) + texelFetch(sb, id) + vec4(texelFetch(usb, id + 1)) + vec4(texture(us, v.xyz)) +\n"
                  "  vec4(texture(ua, v.xyz)); }\n");
    glsl330_build("330_fragment_vars", vs, nullptr,
                  "#version 330\nlayout(origin_upper_left, pixel_center_integer) in vec4 gl_FragCoord; in vec4 v; out vec4 o;\n"
                  "void main() { o = gl_FragCoord + vec4(gl_PointCoord, float(gl_FrontFacing), float(gl_PrimitiveID));\n"
                  "  gl_FragDepth = v.z; if (v.w < 0.0) discard; }\n");
    glsl330_build("330_dual_source", vs, nullptr,
                  "#version 330\nin vec4 v; layout(location = 0, index = 0) out vec4 c0; layout(location = 0, index = 1) out vec4 c1;\n"
                  "void main() { c0 = v; c1 = v.wzyx; }\n");
    glsl330_build("330_uniform_blocks", "#version 330\nlayout(std140) uniform T { mat4 mvp; vec4 tint[4]; } t;\n"
                  "layout(shared, row_major) uniform R { mat3x4 m; ivec2 k; };\nin vec4 p; out vec4 v;\n"
                  "void main() { gl_Position = t.mvp * p; v = t.tint[gl_VertexID & 3] + (m * p.xyz).wzyx + vec4(k, 0, 0); }\n",
                  nullptr, "#version 330\nlayout(packed) uniform F { float f[3]; uvec4 u; };\nin vec4 v; out vec4 o;\n"
                  "void main() { o = v * f[int(v.x) % 3] + vec4(u); }\n");
    glsl330_build("330_geometry", vs,
                  "#version 330\nlayout(triangles) in; layout(triangle_strip, max_vertices = 6) out; in vec4 v[]; flat in int id[];\n"
                  "out vec4 gv; flat out int gid;\n"
                  "void main() { for (int k = 0; k < 2; ++k) { for (int i = 0; i < gl_in.length(); ++i) {\n"
                  "  gl_Position = gl_in[i].gl_Position; gl_ClipDistance[0] = gl_in[i].gl_ClipDistance[0]; gl_PointSize = gl_in[i].gl_PointSize;\n"
                  "  gv = v[i]; gid = id[i] + gl_PrimitiveIDIn; gl_PrimitiveID = gl_PrimitiveIDIn; gl_Layer = k; EmitVertex(); }\n"
                  "  EndPrimitive(); } }\n",
                  "#version 330\nin vec4 gv; flat in int gid; out vec4 o; void main() { o = gv + float(gid + gl_PrimitiveID); }\n");
}

// --- compute: IR interpreter blocks vs simulated quads of a block, compared by storage buffer contents ---
// Storage image of a compute test: pitch-linear layers from `off`, texels converted as sw_compute (sw_fmt.h)
struct CsImg {
    abi::PipeFmt fmt = abi::PipeFmt::kNone;
    ImgFmt d; // the driver's descriptor of fmt, written out independently of nv-tesla/pipe.cc
    TexTarget target = TexTarget::k2D;
    uint32_t w = 1, h = 1, layers = 1, pad = 0, off = 0;
    uint32_t bpp = 0, pitch = 0, slice = 0;
    void (*unpack)(const uint8_t*, float[4]) = nullptr;
    void (*pack)(const float[4], uint8_t*) = nullptr;
    void (*unpack_i)(const uint8_t*, uint32_t[4]) = nullptr;
    void (*pack_i)(const uint32_t[4], uint8_t*) = nullptr;
    uint32_t bytes() const { return off + slice * layers + 16; }
};
template <abi::PipeFmt F> void cs_img_ops(CsImg& i) {
    using P = gpu::sw::Px<F>;
    i.bpp = P::kBytes;
    if constexpr (gpu::sw::px_int<F>()) i.unpack_i = P::unpack_i, i.pack_i = P::pack_i;
    else i.unpack = P::unpack, i.pack = P::pack;
}
static bool cs_img_init(CsImg& i) {
    switch (i.fmt) {
#define CS_IMG_FMT(n) \
    case abi::PipeFmt::n: cs_img_ops<abi::PipeFmt::n>(i); break;
        SW_COLOR_FORMATS(CS_IMG_FMT)
#undef CS_IMG_FMT
    default: return false;
    }
    i.pitch = i.w * i.bpp + i.pad, i.slice = i.pitch * i.h;
    return true;
}
// texel of coordinates c (x, y, layer per target as sw_compute texel()), nullptr outside
static uint8_t* cs_texel(const CsImg& i, std::vector<uint8_t>& mem, const uint32_t c[3]) {
    uint32_t y = 0, z = 0;
    switch (i.target) {
    case TexTarget::k1D: case TexTarget::kBuffer: break;
    case TexTarget::k1DArray: z = c[1]; break;
    case TexTarget::k2D: y = c[1]; break;
    default: y = c[1], z = c[2]; break;
    }
    if (c[0] >= i.w || y >= i.h || z >= i.layers) return nullptr;
    return mem.data() + i.off + z * i.slice + y * i.pitch + c[0] * i.bpp;
}

struct CsMem {
    std::vector<uint8_t>* sb[32] = {};
    std::vector<uint8_t> shared;
    std::vector<uint8_t>* img[32] = {};
    const CsImg* imgs[32] = {};
};
static uint8_t* cs_dword(std::vector<uint8_t>* b, uint32_t a) { return !b || (a & 3) || uint64_t{a} + 4 > b->size() ? nullptr : b->data() + a; }
static uint32_t cs_atom(ir::AtomOp op, uint32_t old, uint32_t v, uint32_t cmp) {
    switch (op) {
    case ir::AtomOp::kAdd: return old + v;
    case ir::AtomOp::kIMin: return int32_t(v) < int32_t(old) ? v : old;
    case ir::AtomOp::kIMax: return int32_t(v) > int32_t(old) ? v : old;
    case ir::AtomOp::kUMin: return v < old ? v : old;
    case ir::AtomOp::kUMax: return v > old ? v : old;
    case ir::AtomOp::kAnd: return old & v;
    case ir::AtomOp::kOr: return old | v;
    case ir::AtomOp::kXor: return old ^ v;
    case ir::AtomOp::kXchg: return v;
    case ir::AtomOp::kCmpXchg: return old == cmp ? v : old;
    }
    return old;
}
// sw_compute mem_access semantics
static void cs_ref_mem(void* user, const ir::interp::MemReq& q) {
    CsMem& cm = *static_cast<CsMem*>(user);
    for (unsigned l = 0; l < 4; ++l) {
        if (!((q.lanes >> l) & 1)) continue;
        if (q.op == Op::kLdImg || q.op == Op::kStImg || q.op == Op::kAtomImg) {
            const CsImg& im = *cm.imgs[q.unit];
            const uint32_t c[3] = {q.src[0]->v[0][l], q.src[0]->v[1][l], q.src[0]->v[2][l]};
            uint8_t* p = cs_texel(im, *cm.img[q.unit], c);
            uint32_t v[4] = {0, 0, 0, 0};
            if (q.op == Op::kAtomImg) {
                const bool w32 = im.fmt == abi::PipeFmt::kR32Uint || im.fmt == abi::PipeFmt::kR32Sint ||
                                 (im.fmt == abi::PipeFmt::kR32Float && q.atom == ir::AtomOp::kXchg);
                uint32_t old = 0;
                if (p && w32) {
                    std::memcpy(&old, p, 4);
                    const uint32_t n = cs_atom(q.atom, old, q.src[1]->v[0][l], q.src[2]->v[0][l]);
                    std::memcpy(p, &n, 4);
                }
                q.dst->v[0][l] = old;
                for (unsigned k = 1; k < 4; ++k) q.dst->v[k][l] = 0;
            } else if (q.op == Op::kLdImg) {
                if (p && im.unpack_i) {
                    im.unpack_i(p, v);
                } else if (p) {
                    float f[4];
                    im.unpack(p, f);
                    for (unsigned k = 0; k < 4; ++k) v[k] = U(f[k]);
                }
                for (unsigned k = 0; k < 4; ++k) q.dst->v[k][l] = v[k];
            } else if (p) {
                for (unsigned k = 0; k < 4; ++k) v[k] = q.src[1]->v[k][l];
                if (im.pack_i) {
                    im.pack_i(v, p);
                } else {
                    float f[4];
                    for (unsigned k = 0; k < 4; ++k) f[k] = F(v[k]);
                    im.pack(f, p);
                }
            }
            continue;
        }
        const bool g = q.op == Op::kLdG || q.op == Op::kStG || q.op == Op::kAtomG;
        std::vector<uint8_t>* b = g ? cm.sb[q.unit] : &cm.shared;
        const uint32_t a = q.src[0]->v[0][l];
        if (q.op == Op::kAtomG || q.op == Op::kAtomS) {
            uint8_t* p = cs_dword(b, a);
            uint32_t old = 0;
            if (p) {
                std::memcpy(&old, p, 4);
                const uint32_t v = cs_atom(q.atom, old, q.src[1]->v[0][l], q.src[2]->v[0][l]);
                std::memcpy(p, &v, 4);
            }
            q.dst->v[0][l] = old;
            continue;
        }
        const bool st = q.op == Op::kStG || q.op == Op::kStS;
        for (unsigned c = 0; c < 4; ++c) {
            if (!((q.mask >> c) & 1)) continue;
            uint8_t* p = cs_dword(b, a + 4 * c);
            if (st) {
                if (p) std::memcpy(p, &q.src[1]->v[c][l], 4);
            } else {
                uint32_t v = 0;
                if (p) std::memcpy(&v, p, 4);
                q.dst->v[c][l] = v;
            }
        }
    }
}

struct CsRun {
    uint32_t groups[3] = {3, 2, 2};
    std::vector<uint32_t> sizes; // storage buffer bytes by binding
    bool expect_vram = false;
    uint32_t min_changed = 1; // words of buffer 0 the dispatch must change
    const std::vector<uint32_t>* want0 = nullptr; // expected words of buffer 0 (the IR result is checked too)
    std::vector<CsImg> images; // by IR image unit
    float tol = 0; // > 0: buffer words compare as floats within this relative error (NaN equals NaN)
};

static bool cs_near(uint32_t a, uint32_t b, float rel, float abs_tol) {
    if (a == b) return true;
    const float x = F(a), y = F(b);
    if (std::isnan(x) && std::isnan(y)) return true;
    const float m = std::fabs(x) > std::fabs(y) ? std::fabs(x) : std::fabs(y);
    return std::fabs(x - y) <= rel * m + abs_tol;
}

// Texels of a hardware image against the reference: one conversion step for normalized and small float formats
static bool cs_img_same(const char* name, uint32_t u, const CsImg& im, const std::vector<uint8_t>& ref, const std::vector<uint8_t>& hw) {
    uint32_t nc = 0;
    while (nc < 4 && im.d.bits[nc]) ++nc;
    for (size_t i = 0; i < ref.size(); ++i) {
        const size_t o = i < im.off ? ~size_t{0} : i - im.off, in_row = o % im.slice % im.pitch;
        const bool texel = i >= im.off && o < size_t{im.slice} * im.layers && in_row < size_t{im.w} * im.bpp;
        if (ref[i] == hw[i]) continue;
        if (!texel) {
            CHECK(false, "%s: image %u byte %zu outside the texels: ir %02x hw %02x", name, u, i, ref[i], hw[i]);
            return false;
        }
        const size_t t = i - in_row % im.bpp;
        if (im.d.srgb) { // encoded bytes: one code apart at most
            for (uint32_t c = 0; c < im.bpp; ++c)
                if (ref[t + c] - hw[t + c] > 1 || hw[t + c] - ref[t + c] > 1) {
                    CHECK(false, "%s: image %u sRGB texel at byte %zu: ir %02x hw %02x", name, u, t + c, ref[t + c], hw[t + c]);
                    return false;
                }
            i = t + im.bpp - 1;
            continue;
        }
        uint32_t a[4], b[4];
        if (im.unpack_i) {
            im.unpack_i(&ref[t], a), im.unpack_i(&hw[t], b);
        } else {
            float fa[4], fb[4];
            im.unpack(&ref[t], fa), im.unpack(&hw[t], fb);
            for (unsigned k = 0; k < 4; ++k) a[k] = U(fa[k]), b[k] = U(fb[k]);
        }
        for (unsigned c = 0; c < 4; ++c) {
            const unsigned m = im.d.bgra && c != 3 ? 2 - c : c, bits = m < nc ? im.d.bits[m] : 0;
            float rel = 0, step = 0;
            if (im.d.kind == kImgUnorm && bits) step = 1.01f / float((1u << bits) - 1);
            if (im.d.kind == kImgSnorm && bits) step = 1.01f / float((1u << (bits - 1)) - 1);
            if (im.d.kind == kImgFloat && bits && bits < 32) rel = bits == 16 ? 1.01f / 1024 : 1.01f / 32;
            if (im.unpack_i ? a[c] != b[c] : !cs_near(a[c], b[c], rel, step)) {
                CHECK(false, "%s: image %u texel at byte %zu component %u: ir %08x hw %08x", name, u, t, c, a[c], b[c]);
                return false;
            }
        }
        i = t + im.bpp - 1;
    }
    return true;
}

static bool cs_run(const char* name, const Module& m, const CsRun& r) {
    const char* err = nullptr;
    if (!ir::validate(m, &err)) {
        CHECK(false, "%s: invalid module: %s", name, err);
        return false;
    }
    G80Program prog;
    G80Options o;
    ImgFmt fm[32];
    for (size_t u = 0; u < r.images.size(); ++u) fm[u] = r.images[u].d;
    o.image_fmt = fm;
    if (!g80_compile(m, o, prog, &err)) {
        CHECK(false, "%s: compile failed: %s", name, err);
        return false;
    }
    dump(name, m, prog);
    CHECK((prog.vram_shared != 0) == r.expect_vram, "%s: shared memory in %s", name, prog.vram_shared ? "VRAM" : "s[]");
    CHECK(prog.shared_bytes >= 0x10 && prog.shared_bytes <= kG80SharedMax && prog.shared_bytes % 0x40 == 0, "%s: SHARED_SIZE %x", name, prog.shared_bytes);
    ir::interp::Program* ip = ir::interp::create(m);
    if (!ip) {
        CHECK(false, "%s: interp create", name);
        return false;
    }
    const uint32_t* ls = m.local_size;
    const uint32_t threads = ls[0] * ls[1] * ls[2], nq = (threads + 3) / 4;
    std::vector<std::vector<uint8_t>> ref(r.sizes.size()), hw(r.sizes.size());
    Rng rng{0x1234567ull ^ std::strlen(name)};
    for (size_t b = 0; b < r.sizes.size(); ++b) {
        ref[b].resize(r.sizes[b]);
        for (auto& x : ref[b]) x = uint8_t(rng.next() >> 24);
        hw[b] = ref[b];
    }
    const std::vector<uint8_t> init0 = ref[0];
    CsMem cm;
    for (size_t b = 0; b < r.sizes.size(); ++b) cm.sb[b] = &ref[b];
    std::vector<CsImg> imgs = r.images;
    std::vector<std::vector<uint8_t>> iref(imgs.size()), ihw(imgs.size());
    for (size_t u = 0; u < imgs.size(); ++u) {
        if (!cs_img_init(imgs[u])) {
            CHECK(false, "%s: image %zu format", name, u);
            return false;
        }
        iref[u].resize(imgs[u].bytes());
        for (auto& x : iref[u]) x = uint8_t(rng.next() >> 24);
        ihw[u] = iref[u];
        cm.img[u] = &iref[u], cm.imgs[u] = &imgs[u];
    }
    std::vector<uint8_t> vram, flush(kG80FlushBytes, 0);
    bool ok = true;
    for (uint32_t gz = 0; gz < r.groups[2] && ok; ++gz) {
        // one launch per z slice: s[0x10] group base (USER_PARAM), c[0] group counts, buffer dwords; 0x00 unused
        std::vector<uint8_t> c0(kG80ImgInfo + kG80MaxImages * kG80ImgInfoStride, 0);
        const uint32_t hdr[8] = {0xdead, 0xdead, 0xdead, 0xdead, r.groups[0], r.groups[1], r.groups[2], 0};
        std::memcpy(c0.data(), hdr, sizeof(hdr));
        for (size_t b = 0; b < r.sizes.size(); ++b) {
            const uint32_t w = r.sizes[b] / 4;
            std::memcpy(&c0[0x20 + 4 * b], &w, 4);
        }
        for (uint32_t u = 0, k = 0; u < imgs.size(); ++u) {
            if (!(prog.img_units >> u & 1)) continue;
            const CsImg& im = imgs[u];
            const uint32_t info[6] = {im.off, im.pitch, im.slice, im.w, im.h, im.layers};
            std::memcpy(&c0[kG80ImgInfo + kG80ImgInfoStride * k++], info, sizeof(info));
        }
        vram.assign(size_t{prog.vram_shared} * r.groups[0] * r.groups[1], 0xa5);
        for (uint32_t gy = 0; gy < r.groups[1] && ok; ++gy)
            for (uint32_t gx = 0; gx < r.groups[0] && ok; ++gx) {
                const uint32_t gid[3] = {gx, gy, gz};
                // reference block
                cm.shared.assign(m.shared_bytes, 0xa5);
                std::vector<ir::interp::Machine> im(nq);
                std::vector<bool> fin(nq, false);
                for (uint32_t q = 0; q < nq; ++q) {
                    ir::interp::Machine& x = im[q];
                    x.bind(ip);
                    x.set_mem(cs_ref_mem, &cm);
                    uint32_t lanes = 0;
                    for (uint32_t l = 0; l < 4; ++l) {
                        const uint32_t t = q * 4 + l;
                        if (t >= threads) continue;
                        lanes |= 1u << l;
                        const uint32_t lid[3] = {t % ls[0], t / ls[0] % ls[1], t / (ls[0] * ls[1])};
                        for (uint32_t i = 0; i < m.inputs.size(); ++i)
                            for (unsigned c = 0; c < 3; ++c) {
                                uint32_t v = 0;
                                switch (m.inputs[i].sem) {
                                case Sem::kLocalId: v = lid[c]; break;
                                case Sem::kGroupId: v = gid[c]; break;
                                case Sem::kNumGroups: v = r.groups[c]; break;
                                case Sem::kGlobalId: v = gid[c] * ls[c] + lid[c]; break;
                                case Sem::kLocalIndex: v = c ? 0 : t; break;
                                default: break;
                                }
                                x.in(i)->v[c][l] = v;
                            }
                    }
                    x.start(lanes, false, true);
                }
                for (bool any = true; any;) {
                    any = false;
                    for (uint32_t q = 0; q < nq; ++q)
                        if (!fin[q]) fin[q] = im[q].resume(), any |= !fin[q];
                }
                // simulated block
                std::vector<uint8_t> sh(prog.shared_bytes, 0xa5);
                const uint16_t h16[8] = {1, uint16_t(ls[0]), uint16_t(ls[1]), uint16_t(ls[2]), uint16_t(r.groups[0]),
                                         uint16_t(r.groups[1]), uint16_t(gx), uint16_t(gy)};
                std::memcpy(sh.data(), h16, sizeof(h16));
                const uint32_t base[3] = {0, 0, gz};
                std::memcpy(sh.data() + 0x10, base, sizeof(base));
                std::vector<sim::Machine> sm(nq);
                std::vector<uint32_t> lanes(nq, 0);
                std::vector<bool> done(nq, false);
                for (uint32_t q = 0; q < nq; ++q) {
                    sim::Machine& x = sm[q];
                    x.alloc_temp = prog.alloc_temp, x.local_bytes = prog.local_bytes, x.shared = &sh;
                    x.cbuf[0] = c0;
                    for (size_t b = 0; b < hw.size(); ++b) x.gmem[b] = &hw[b];
                    for (uint32_t u = 0, k = 0; u < imgs.size(); ++u)
                        if (prog.img_units >> u & 1) x.gmem[prog.img_slot[k++]] = &ihw[u];
                    x.gmem[kG80SharedSlot] = &vram, x.gmem[kG80FlushSlot] = &flush;
                    for (uint32_t l = 0; l < 4; ++l) {
                        const uint32_t t = q * 4 + l;
                        if (t >= threads) continue;
                        lanes[q] |= 1u << l;
                        x.r[l][0] = t % ls[0] | (t / ls[0] % ls[1]) << 16 | (t / (ls[0] * ls[1])) << 26;
                    }
                }
                for (bool first = true, any = true; any && ok; first = false) {
                    any = false;
                    for (uint32_t q = 0; q < nq && ok; ++q) {
                        if (done[q]) continue;
                        if (!sm[q].run(prog.code.begin(), prog.code.size(), lanes[q], 1u << 20, !first)) {
                            CHECK(false, "%s: sim error: %s at %04x: %016llx", name, sm[q].error, sm[q].last_pc, (unsigned long long)sm[q].last);
                            ok = false;
                        }
                        done[q] = !sm[q].at_bar, any |= !done[q];
                    }
                }
            }
    }
    for (size_t b = 0; b < hw.size() && ok; ++b)
        for (size_t i = 0; i + 4 <= hw[b].size(); i += 4) {
            uint32_t x, y;
            std::memcpy(&x, &ref[b][i], 4), std::memcpy(&y, &hw[b][i], 4);
            if (r.tol > 0 ? !cs_near(x, y, r.tol, 0) : x != y) {
                CHECK(false, "%s: buffer %zu word %zu: ir %08x hw %08x", name, b, i / 4, x, y);
                ok = false;
                break;
            }
        }
    for (size_t u = 0; u < imgs.size() && ok; ++u) ok = cs_img_same(name, uint32_t(u), imgs[u], iref[u], ihw[u]);
    size_t changed = 0;
    for (size_t i = 0; i + 4 <= hw[0].size(); i += 4) changed += std::memcmp(&init0[i], &hw[0][i], 4) != 0;
    CHECK(changed >= r.min_changed, "%s: %zu words of buffer 0 written, expected %u", name, changed, r.min_changed);
    if (r.want0)
        for (size_t i = 0; i < r.want0->size(); ++i) {
            uint32_t x;
            std::memcpy(&x, &ref[0][4 * i], 4);
            if (x != (*r.want0)[i]) {
                CHECK(false, "%s: ir buffer 0 word %zu: %08x expected %08x", name, i, x, (*r.want0)[i]);
                ok = false;
                break;
            }
        }
    ++g_checks;
    std::printf("  %-26s insns %4u gprs %2u shared %5u vram %5u%s\n", name, prog.insns, prog.alloc_temp, prog.shared_bytes,
                prog.vram_shared, ok ? "" : "  MISMATCH");
    ir::interp::destroy(ip);
    return ok;
}

static ir::Dst rd1(uint32_t t, uint8_t m = 1) { return ir::rdst(t, m); }
static ir::Src rx(uint32_t t, uint8_t c = 0) { return ir::rsrc(t, ir::swz_rep(c)); }

// flat invocation index of the dispatch in t.x: local index + threads * (group.x + groups.x * (group.y + groups.y * group.z))
static uint32_t cs_in(Module& m, Sem sem) {
    for (uint32_t i = 0; i < m.inputs.size(); ++i)
        if (m.inputs[i].sem == sem) return i;
    return m.input(sem, 0, Interp::kSmooth, sem == Sem::kLocalIndex ? 1 : 7);
}
static void cs_flat(Module& m, uint32_t t) {
    const uint32_t li = cs_in(m, Sem::kLocalIndex), g = cs_in(m, Sem::kGroupId), n = cs_in(m, Sem::kNumGroups);
    const uint32_t threads = m.local_size[0] * m.local_size[1] * m.local_size[2];
    m.emit(Op::kIMul, rd1(t), ir::isrc(g, ir::swz_rep(2)), ir::isrc(n, ir::swz_rep(1)));
    m.emit(Op::kIAdd, rd1(t), rx(t), ir::isrc(g, ir::swz_rep(1)));
    m.emit(Op::kIMul, rd1(t), rx(t), ir::isrc(n, ir::swz_rep(0)));
    m.emit(Op::kIAdd, rd1(t), rx(t), ir::isrc(g, ir::swz_rep(0)));
    m.emit(Op::kIMul, rd1(t), rx(t), immu(m, threads, 0, 0, 0));
    m.emit(Op::kIAdd, rd1(t), rx(t), ir::isrc(li, ir::swz_rep(0)));
}

static Module cs_module(uint32_t x, uint32_t y, uint32_t z, uint32_t shared) {
    Module m;
    m.stage = Stage::kCompute;
    m.local_size[0] = x, m.local_size[1] = y, m.local_size[2] = z;
    m.shared_bytes = shared;
    return m;
}

// buffer 0: (local id, local index) and buffer 1: (group id, global id.x) per invocation; 1: counts and global id
static Module cs_ids() {
    Module m = cs_module(5, 3, 2, 0);
    m.sbuf(0, true), m.sbuf(1, true);
    const uint32_t t = m.temp(), a = m.temp(), v = m.temp();
    cs_flat(m, t);
    const uint32_t lid = cs_in(m, Sem::kLocalId), gid = cs_in(m, Sem::kGlobalId), grp = cs_in(m, Sem::kGroupId);
    m.emit(Op::kShl, rd1(a), rx(t), immu(m, 4, 0, 0, 0));
    m.emit(Op::kMov, ir::rdst(v, 7), ir::isrc(lid));
    m.emit(Op::kMov, ir::rdst(v, 8), rx(t));
    m.emit(Op::kStG, ir::Dst{File::kNone, 0xf, false, 0, 0, ir::kNoRel}, rx(a), ir::rsrc(v)).unit = 0;
    m.emit(Op::kMov, ir::rdst(v, 7), ir::isrc(grp));
    m.emit(Op::kMov, ir::rdst(v, 8), ir::isrc(gid, ir::swz_rep(1)));
    m.emit(Op::kStG, ir::Dst{File::kNone, 0xf, false, 0, 0, ir::kNoRel}, rx(a), ir::rsrc(v)).unit = 1;
    // global id .x / .z into the second half of buffer 1
    m.emit(Op::kIAdd, rd1(a), rx(a), immu(m, 3 * 2 * 2 * 30 * 16, 0, 0, 0));
    m.emit(Op::kMov, ir::rdst(v, 3), ir::isrc(gid, ir::swz(0, 2, 0, 0)));
    m.emit(Op::kStG, ir::Dst{File::kNone, 3, false, 0, 0, ir::kNoRel}, rx(a), ir::rsrc(v)).unit = 1;
    return m;
}

static ir::Dst st_mask(uint8_t m) { return ir::Dst{File::kNone, m, false, 0, 0, ir::kNoRel}; }

// shared memory exchange across a barrier and out-of-range shared / storage accesses
static Module cs_shared(uint32_t bytes_per_thread, bool atomics) {
    Module m = cs_module(8, 4, 1, 32 * bytes_per_thread);
    m.sbuf(0, true);
    const uint32_t t = m.temp(), li = m.temp(), a = m.temp(), b = m.temp(), v = m.temp();
    cs_flat(m, t);
    const uint32_t idx = cs_in(m, Sem::kLocalIndex);
    m.emit(Op::kMov, rd1(li), ir::isrc(idx, ir::swz_rep(0)));
    m.emit(Op::kIMul, rd1(a), rx(li), immu(m, bytes_per_thread, 0, 0, 0));
    m.emit(Op::kIAdd, rd1(v), rx(t), immu(m, 0x1000, 0, 0, 0));
    m.emit(Op::kStS, st_mask(1), rx(a), ir::rsrc(v));
    if (atomics) {
        // shared word 0 counts the threads, word 1 keeps the maximum flat index
        m.emit(Op::kAtomS, rd1(b), immu(m, 0, 0, 0, 0), immu(m, 1, 0, 0, 0), immu(m, 0, 0, 0, 0)).atom = ir::AtomOp::kAdd;
        m.emit(Op::kAtomS, rd1(b), immu(m, 4, 0, 0, 0), rx(t), immu(m, 0, 0, 0, 0)).atom = ir::AtomOp::kUMax;
    }
    m.emit(Op::kBarrier);
    // neighbour (li + 1) % 32, and the dword just past the end (reads 0)
    m.emit(Op::kIAdd, rd1(b), rx(li), immu(m, 1, 0, 0, 0));
    m.emit(Op::kAnd, rd1(b), rx(b), immu(m, 31, 0, 0, 0));
    m.emit(Op::kIMul, rd1(b), rx(b), immu(m, bytes_per_thread, 0, 0, 0));
    m.emit(Op::kLdS, ir::rdst(v, 1), rx(b));
    m.emit(Op::kLdS, ir::rdst(v, 2), immu(m, 32 * bytes_per_thread, 0, 0, 0));
    m.emit(Op::kLdS, ir::rdst(v, 0xc), immu(m, 0, 0, 0, 0));
    m.emit(Op::kStS, st_mask(1), immu(m, 32 * bytes_per_thread, 0, 0, 0), ir::rsrc(v)); // dropped
    m.emit(Op::kShl, rd1(a), rx(t), immu(m, 4, 0, 0, 0));
    m.emit(Op::kStG, st_mask(0xf), rx(a), ir::rsrc(v)).unit = 0;
    // storage accesses past the end and at -4 with two components: read 0, dropped
    m.emit(Op::kLdG, ir::rdst(v, 3), immu(m, 0xfffffffcu, 0, 0, 0)).unit = 0;
    m.emit(Op::kStG, st_mask(3), immu(m, 0xfffffffcu, 0, 0, 0), ir::rsrc(v)).unit = 0;
    m.emit(Op::kStG, st_mask(1), immu(m, 0x100000, 0, 0, 0), ir::rsrc(v)).unit = 0;
    return m;
}

// every atomic op on storage words, the returned old values stored per invocation
static Module cs_atomics() {
    Module m = cs_module(6, 1, 1, 0);
    m.sbuf(0, true), m.sbuf(1, true);
    const uint32_t t = m.temp(), a = m.temp(), v = m.temp(), r = m.temp(), c = m.temp();
    cs_flat(m, t);
    m.emit(Op::kIMul, rd1(v), rx(t), immu(m, 0x9e3779b9u, 0, 0, 0));
    m.emit(Op::kShl, rd1(a), rx(t), immu(m, 6, 0, 0, 0));
    const ir::AtomOp ops[10] = {ir::AtomOp::kAdd, ir::AtomOp::kIMin, ir::AtomOp::kIMax, ir::AtomOp::kUMin, ir::AtomOp::kUMax,
                                ir::AtomOp::kAnd, ir::AtomOp::kOr, ir::AtomOp::kXor, ir::AtomOp::kXchg, ir::AtomOp::kCmpXchg};
    for (uint32_t k = 0; k < 10; ++k) {
        // shared words k of buffer 0, results to buffer 1 at t * 64 + 4k
        ir::Inst& in = m.emit(Op::kAtomG, rd1(r), immu(m, 4 * k, 0, 0, 0), rx(v), rx(c));
        in.unit = 0, in.atom = ops[k];
        m.emit(Op::kIAdd, rd1(c), rx(a), immu(m, 4 * k, 0, 0, 0));
        m.emit(Op::kStG, st_mask(1), rx(c), ir::rsrc(r)).unit = 1;
        m.emit(Op::kMov, rd1(c), rx(r)); // the next CAS compares with this old value
    }
    // CAS with the current value of word 9 succeeds for one invocation at a time
    ir::Inst& in = m.emit(Op::kAtomG, rd1(r), immu(m, 36, 0, 0, 0), rx(t), rx(c));
    in.unit = 0, in.atom = ir::AtomOp::kCmpXchg;
    m.emit(Op::kIAdd, rd1(c), rx(a), immu(m, 40, 0, 0, 0));
    m.emit(Op::kStG, st_mask(1), rx(c), ir::rsrc(r)).unit = 1;
    return m;
}

// thread 0 initialises both ends of 16 KiB shared memory in an else branch, then shared atomics count
static Module cs_shared_if() {
    Module m = cs_module(4, 1, 1, 16384);
    m.sbuf(0, true);
    const uint32_t t = m.temp(), v = m.temp();
    cs_flat(m, t);
    const uint32_t li = cs_in(m, Sem::kLocalIndex);
    const ir::Src z = immu(m, 0, 16380, 1, 3);
    m.emit(Op::kIf, {}, ir::isrc(li, ir::swz_rep(0)));
    m.emit(Op::kElse);
    m.emit(Op::kStS, st_mask(1), rep(z, 0), rep(z, 0));
    m.emit(Op::kStS, st_mask(1), rep(z, 1), rep(z, 0));
    m.emit(Op::kEndIf);
    m.emit(Op::kBarrier);
    m.emit(Op::kAtomS, rd1(v), rep(z, 0), rep(z, 2), rep(z, 0)).atom = ir::AtomOp::kAdd;
    m.emit(Op::kAtomS, rd1(v), rep(z, 1), ir::isrc(li, ir::swz_rep(0)), rep(z, 0)).atom = ir::AtomOp::kAdd;
    m.emit(Op::kBarrier);
    m.emit(Op::kLdS, ir::rdst(v, 1), rep(z, 0));
    m.emit(Op::kLdS, ir::rdst(v, 2), immu(m, 16376, 0, 0, 0)); // .y reads the dword after the address
    m.emit(Op::kShl, rd1(t), rx(t), rep(z, 3));
    m.emit(Op::kStG, st_mask(3), rx(t), ir::rsrc(v)).unit = 0;
    return m;
}

// Image unit 0 read at the global id into buffer 0 (16 bytes per invocation) and written changed to unit 1 at the
// same coordinates; the grid reaches past every edge: those loads read 0, the stores are dropped
static Module cs_image_rw(TexTarget t, ir::TexRet ret) {
    Module m = cs_module(4, 2, 1, 0);
    m.sbuf(0, true);
    m.images.push(ir::Image{0, t, ret, false});
    m.images.push(ir::Image{1, t, ret, true});
    const uint32_t f = m.temp(), a = m.temp(), v = m.temp();
    cs_flat(m, f);
    const uint32_t gid = cs_in(m, Sem::kGlobalId);
    ir::Inst& ld = m.emit(Op::kLdImg, ir::rdst(v, 0xf), ir::isrc(gid, ir::swz(0, 1, 2, 2)));
    ld.unit = 0, ld.target = t;
    m.emit(Op::kShl, rd1(a), rx(f), immu(m, 4, 0, 0, 0));
    m.emit(Op::kStG, st_mask(0xf), rx(a), ir::rsrc(v)).unit = 0;
    if (ret == ir::TexRet::kFloat) m.emit(Op::kMad, ir::rdst(v, 0xf), ir::rsrc(v), ir::msrc(m.imm_f(0.5f, -0.5f, 0.5f, 0.25f)), ir::msrc(m.imm_f(0.25f, 0.5f, -0.125f, 0.375f)));
    else m.emit(Op::kIAdd, ir::rdst(v, 0xf), ir::rsrc(v), immu(m, 3, 0xfffffffeu, 0x101, 7));
    ir::Inst& st = m.emit(Op::kStImg, st_mask(0xf), ir::isrc(gid, ir::swz(0, 1, 2, 2)), ir::rsrc(v));
    st.unit = 1, st.target = t;
    return m;
}

// r32ui atomics: unit 0 texel (x & 3, k) takes op k from every invocation (order independent); unit 1 texel (x, y)
// is one invocation's: exchange, then compare-exchange with the value it holds, the old values to buffer 0
static Module cs_image_atomics(ir::TexRet ret) {
    Module m = cs_module(4, 2, 1, 0);
    m.sbuf(0, true);
    m.images.push(ir::Image{0, TexTarget::k2D, ret, true});
    m.images.push(ir::Image{1, TexTarget::k2D, ret, true});
    const uint32_t f = m.temp(), a = m.temp(), v = m.temp(), c = m.temp(), r = m.temp();
    cs_flat(m, f);
    const uint32_t gid = cs_in(m, Sem::kGlobalId);
    m.emit(Op::kIMul, rd1(v), rx(f), immu(m, 0x9e3779b9u, 0, 0, 0));
    m.emit(Op::kAnd, rd1(c), ir::isrc(gid, ir::swz_rep(0)), immu(m, 3, 0, 0, 0));
    const ir::AtomOp ops[8] = {ir::AtomOp::kAdd, ir::AtomOp::kIMin, ir::AtomOp::kIMax, ir::AtomOp::kUMin, ir::AtomOp::kUMax,
                               ir::AtomOp::kAnd, ir::AtomOp::kOr, ir::AtomOp::kXor};
    for (uint32_t k = 0; k < 8; ++k) {
        m.emit(Op::kMov, ir::rdst(c, 2), immu(m, 0, k, 0, 0));
        ir::Inst& at = m.emit(Op::kAtomImg, rd1(r), ir::rsrc(c), rx(v), immu(m, 0, 0, 0, 0));
        at.unit = 0, at.target = TexTarget::k2D, at.atom = ops[k];
    }
    m.emit(Op::kShl, rd1(a), rx(f), immu(m, 3, 0, 0, 0));
    ir::Inst& x = m.emit(Op::kAtomImg, rd1(r), ir::isrc(gid, ir::swz(0, 1, 1, 1)), rx(v), immu(m, 0, 0, 0, 0));
    x.unit = 1, x.target = TexTarget::k2D, x.atom = ir::AtomOp::kXchg;
    m.emit(Op::kIAdd, rd1(c), rx(v), immu(m, 1, 0, 0, 0));
    ir::Inst& cx = m.emit(Op::kAtomImg, ir::rdst(r, 2), ir::isrc(gid, ir::swz(0, 1, 1, 1)), rx(c), rx(v));
    cx.unit = 1, cx.target = TexTarget::k2D, cx.atom = ir::AtomOp::kCmpXchg;
    m.emit(Op::kStG, st_mask(3), rx(a), ir::rsrc(r)).unit = 0;
    return m;
}

// r32f exchange (bits unchanged): each invocation swaps its value into texel (x, y) of unit 0, the old one to buffer 0
static Module cs_image_xchg_f() {
    Module m = cs_module(4, 2, 1, 0);
    m.sbuf(0, true);
    m.images.push(ir::Image{0, TexTarget::k2D, ir::TexRet::kFloat, true});
    const uint32_t f = m.temp(), a = m.temp(), v = m.temp(), r = m.temp();
    cs_flat(m, f);
    const uint32_t gid = cs_in(m, Sem::kGlobalId);
    m.emit(Op::kIMul, rd1(v), rx(f), immu(m, 0x9e3779b9u, 0, 0, 0));
    m.emit(Op::kShl, rd1(a), rx(f), immu(m, 2, 0, 0, 0));
    ir::Inst& x = m.emit(Op::kAtomImg, rd1(r), ir::isrc(gid, ir::swz(0, 1, 1, 1)), rx(v), immu(m, 0, 0, 0, 0));
    x.unit = 0, x.target = TexTarget::k2D, x.atom = ir::AtomOp::kXchg;
    m.emit(Op::kStG, st_mask(1), rx(a), ir::rsrc(r)).unit = 0;
    return m;
}

static ImgFmt img_desc(uint8_t b0, uint8_t b1, uint8_t b2, uint8_t b3, ImgKind k, bool bgra = false, bool srgb = false) {
    ImgFmt d;
    d.bits[0] = b0, d.bits[1] = b1, d.bits[2] = b2, d.bits[3] = b3, d.kind = k, d.bgra = bgra, d.srgb = srgb;
    return d;
}

static void cs_image_tests() {
    using PF = abi::PipeFmt;
    struct Case {
        const char* name;
        PF fmt;
        ImgFmt d;
    };
    const Case cases[] = {
        {"rgba8", PF::kR8G8B8A8Unorm, img_desc(8, 8, 8, 8, kImgUnorm)},
        {"bgra8", PF::kB8G8R8A8Unorm, img_desc(8, 8, 8, 8, kImgUnorm, true)},
        {"rgba8_snorm", PF::kR8G8B8A8Snorm, img_desc(8, 8, 8, 8, kImgSnorm)},
        {"rgba8ui", PF::kR8G8B8A8Uint, img_desc(8, 8, 8, 8, kImgUint)},
        {"rgba8i", PF::kR8G8B8A8Sint, img_desc(8, 8, 8, 8, kImgSint)},
        {"r8", PF::kR8Unorm, img_desc(8, 0, 0, 0, kImgUnorm)},
        {"rg8_snorm", PF::kR8G8Snorm, img_desc(8, 8, 0, 0, kImgSnorm)},
        {"r8i", PF::kR8Sint, img_desc(8, 0, 0, 0, kImgSint)},
        {"r16f", PF::kR16Float, img_desc(16, 0, 0, 0, kImgFloat)},
        {"rg16f", PF::kR16G16Float, img_desc(16, 16, 0, 0, kImgFloat)},
        {"rgba16f", PF::kR16G16B16A16Float, img_desc(16, 16, 16, 16, kImgFloat)},
        {"rgba16", PF::kR16G16B16A16Unorm, img_desc(16, 16, 16, 16, kImgUnorm)},
        {"rg16_snorm", PF::kR16G16Snorm, img_desc(16, 16, 0, 0, kImgSnorm)},
        {"r16ui", PF::kR16Uint, img_desc(16, 0, 0, 0, kImgUint)},
        {"rgba16i", PF::kR16G16B16A16Sint, img_desc(16, 16, 16, 16, kImgSint)},
        {"r32f", PF::kR32Float, img_desc(32, 0, 0, 0, kImgFloat)},
        {"rg32f", PF::kR32G32Float, img_desc(32, 32, 0, 0, kImgFloat)},
        {"rgba32f", PF::kR32G32B32A32Float, img_desc(32, 32, 32, 32, kImgFloat)},
        {"r32ui", PF::kR32Uint, img_desc(32, 0, 0, 0, kImgUint)},
        {"rgba32i", PF::kR32G32B32A32Sint, img_desc(32, 32, 32, 32, kImgSint)},
        {"rgb10a2", PF::kR10G10B10A2Unorm, img_desc(10, 10, 10, 2, kImgUnorm)},
        {"rgb10a2ui", PF::kR10G10B10A2Uint, img_desc(10, 10, 10, 2, kImgUint)},
        {"r11g11b10f", PF::kR11G11B10Float, img_desc(11, 11, 10, 0, kImgFloat)},
        {"b5g6r5", PF::kB5G6R5Unorm, img_desc(5, 6, 5, 0, kImgUnorm, true)},
        {"b5g5r5a1", PF::kB5G5R5A1Unorm, img_desc(5, 5, 5, 1, kImgUnorm, true)},
        {"b4g4r4a4", PF::kB4G4R4A4Unorm, img_desc(4, 4, 4, 4, kImgUnorm, true)},
        {"rgba8_srgb", PF::kR8G8B8A8Srgb, img_desc(8, 8, 8, 8, kImgUnorm, false, true)},
        {"bgra8_srgb", PF::kB8G8R8A8Srgb, img_desc(8, 8, 8, 8, kImgUnorm, true, true)},
    };
    auto run = [&](const char* tag, const Case& c, TexTarget t, uint32_t w, uint32_t h, uint32_t layers, uint32_t pad) {
        CsRun r;
        r.groups[0] = 2, r.groups[1] = t == TexTarget::k1D || t == TexTarget::kBuffer ? 1 : 3, r.groups[2] = 3;
        r.sizes = {r.groups[0] * r.groups[1] * r.groups[2] * 8 * 16};
        r.tol = c.d.srgb ? 1e-4f : 1e-6f, r.min_changed = 1;
        CsImg im;
        im.fmt = c.fmt, im.d = c.d, im.target = t, im.w = w, im.h = h, im.layers = layers, im.pad = pad, im.off = 0x44;
        r.images = {im, im};
        const bool integer = c.d.kind == kImgUint || c.d.kind == kImgSint;
        const ir::TexRet ret = c.d.kind == kImgUint ? ir::TexRet::kUint : integer ? ir::TexRet::kInt : ir::TexRet::kFloat;
        std::string n = std::string("cs_img_") + c.name + tag;
        cs_run(n.c_str(), cs_image_rw(t, ret), r);
    };
    for (const Case& c : cases) run("", c, TexTarget::k2D, 7, 5, 1, 12);
    const Case& rgba8 = cases[0];
    const Case& r32f = cases[15];
    for (const Case* c : {&rgba8, &r32f}) {
        run("_1d", *c, TexTarget::k1D, 7, 1, 1, 0);
        run("_buffer", *c, TexTarget::kBuffer, 6, 1, 1, 0);
        run("_1darray", *c, TexTarget::k1DArray, 7, 1, 4, 0);
        run("_2darray", *c, TexTarget::k2DArray, 7, 5, 2, 4);
        run("_3d", *c, TexTarget::k3D, 7, 5, 2, 0);
    }
    for (const bool sgn : {false, true}) {
        CsRun a;
        a.groups[0] = 2, a.groups[1] = 2, a.groups[2] = 1;
        a.sizes = {2 * 2 * 8 * 8};
        CsImg im;
        im.fmt = sgn ? abi::PipeFmt::kR32Sint : abi::PipeFmt::kR32Uint, im.d = img_desc(32, 0, 0, 0, sgn ? kImgSint : kImgUint);
        im.w = 4, im.h = 8, im.off = 0x10;
        CsImg one = im;
        one.w = 8, one.h = 4, one.pad = 8;
        a.images = {im, one};
        cs_run(sgn ? "cs_img_atomics_r32i" : "cs_img_atomics_r32ui", cs_image_atomics(sgn ? ir::TexRet::kInt : ir::TexRet::kUint), a);
    }
    {
        CsRun a;
        a.groups[0] = 2, a.groups[1] = 2, a.groups[2] = 1;
        a.sizes = {2 * 2 * 8 * 4};
        CsImg im;
        im.fmt = abi::PipeFmt::kR32Float, im.d = img_desc(32, 0, 0, 0, kImgFloat);
        im.w = 8, im.h = 4, im.off = 0x10, im.pad = 8;
        a.images = {im};
        cs_run("cs_img_xchg_r32f", cs_image_xchg_f(), a);
    }
}

static void cs_tests() {
    std::printf("compute:\n");
    CsRun r;
    const uint32_t ninv = 3 * 2 * 2 * 30;
    r.sizes = {ninv * 16, ninv * 16 + ninv * 8};
    r.min_changed = ninv * 3; // local id x of 0 and the first invocation may keep a word
    cs_run("cs_ids", cs_ids(), r);
    CsRun s;
    s.sizes = {3 * 2 * 2 * 32 * 16 - 20}; // the last invocation's last dwords are out of range
    s.min_changed = 3 * 2 * 2 * 32 * 3;
    cs_run("cs_shared", cs_shared(4, false), s);
    cs_run("cs_shared_vec", cs_shared(16, false), s);
    s.expect_vram = true;
    cs_run("cs_shared_atomics", cs_shared(4, true), s);
    cs_run("cs_shared_16k", cs_shared(512, false), s);
    s.min_changed = 3 * 2 * 2 * 4 * 2; // two words per invocation
    std::vector<uint32_t> want_if;
    for (uint32_t i = 0; i < 3 * 2 * 2 * 4; ++i) want_if.push_back(4), want_if.push_back(6);
    s.want0 = &want_if;
    cs_run("cs_shared_if", cs_shared_if(), s);
    s.want0 = nullptr;
    CsRun a;
    a.sizes = {64, 3 * 2 * 2 * 6 * 64};
    a.min_changed = 9;
    cs_run("cs_atomics", cs_atomics(), a);
    a.groups[0] = 1, a.groups[1] = 1, a.groups[2] = 1;
    a.sizes = {64, 6 * 64};
    cs_run("cs_atomics_1", cs_atomics(), a);
    cs_image_tests();
}

// --- geometry programs: the emitted vertices of the IR interpreter against the simulated GP ---
struct GsEv {
    bool end;
    std::vector<uint32_t> v; // written output components in module order
};
struct GsRec {
    const Module* m;
    const G80Program* p;
    ir::interp::Machine* im;
    sim::Machine* sm;
    std::vector<GsEv> ev[4];
};

static bool gs_written(const Module& m, size_t oi, unsigned c) {
    const Sem s = m.outputs[oi].sem;
    if (c && (s == Sem::kPointSize || s == Sem::kFog || s == Sem::kPrimitiveId || s == Sem::kLayer)) return false;
    for (const auto& ins : m.code)
        if (ins.dst.file == File::kOutput && ins.dst.index == oi && ((ins.dst.mask >> c) & 1)) return true;
    return false;
}

static void gs_emit_ir(void* u, uint32_t lanes, bool end, uint32_t) { // G80 geometry has stream 0 only
    GsRec& r = *static_cast<GsRec*>(u);
    for (unsigned l = 0; l < 4; ++l) {
        if (!((lanes >> l) & 1)) continue;
        GsEv e{end, {}};
        for (size_t oi = 0; !end && oi < r.m->outputs.size(); ++oi)
            for (unsigned c = 0; c < 4; ++c)
                if (gs_written(*r.m, oi, c)) e.v.push_back(r.im->out(uint32_t(oi))->v[c][l]);
        r.ev[l].push_back(e);
    }
}

static void gs_emit_hw(void* u, uint32_t lanes, bool end) {
    GsRec& r = *static_cast<GsRec*>(u);
    for (unsigned l = 0; l < 4; ++l) {
        if (!((lanes >> l) & 1)) continue;
        GsEv e{end, {}};
        for (size_t oi = 0; !end && oi < r.m->outputs.size(); ++oi) {
            const G80Io& g = r.p->outputs[oi];
            for (unsigned c = 0; c < 4; ++c)
                if (gs_written(*r.m, oi, c))
                    e.v.push_back((g.mask >> c) & 1 ? r.sm->out[l][g.slot + popc(g.mask & ((1u << c) - 1))] : 0xbadbad00u);
        }
        r.ev[l].push_back(e);
    }
}

// Vertices past max_vertices are dropped (interp.h; GP_VERTEX_OUTPUT_COUNT on the GPU)
static std::vector<GsEv> gs_clip(const std::vector<GsEv>& ev, unsigned max) {
    std::vector<GsEv> out;
    unsigned n = 0;
    for (const GsEv& e : ev)
        if (e.end || n++ < max) out.push_back(e);
    return out;
}

// Strip restarts that end no vertices do not change the output
static std::vector<GsEv> gs_strips(const std::vector<GsEv>& ev) {
    std::vector<GsEv> out;
    for (const GsEv& e : ev)
        if (!e.end || (!out.empty() && !out.back().end)) out.push_back(e);
    if (!out.empty() && out.back().end) out.pop_back();
    return out;
}

static bool gs_diff_run(const char* name, const Module& m, unsigned trials, uint32_t lanes = 0xf, const std::vector<uint8_t>* cbufs = nullptr,
                        const G80Options& co = G80Options{}, bool pos_w = false) {
    const char* err = nullptr;
    if (!ir::validate(m, &err)) {
        CHECK(false, "%s: invalid module: %s", name, err);
        return false;
    }
    G80Program prog;
    if (!g80_compile(m, co, prog, &err)) {
        CHECK(false, "%s: compile failed: %s", name, err);
        return false;
    }
    dump(name, m, prog);
    const uint32_t want_prim = m.gs_out == ir::GsPrim::kPoints ? 1 : m.gs_out == ir::GsPrim::kLines ? 2 : 3;
    const unsigned runs = m.gs_invocations, total = m.gs_max_vertices * runs;
    CHECK(prog.gp_prim == want_prim && prog.gp_vertices == (total ? total : 1u), "%s: GP state", name);
    ir::interp::Program* ip = ir::interp::create(m);
    ir::interp::Machine im;
    CHECK(ip && im.bind(ip), "%s: interp bind", name);
    if (!ip) return false;
    im.set_tex(ir_tex, nullptr);
    const unsigned nv = ir::gs_prim_vertices(m.gs_in);
    Rng rng{0x2545f4914f6cdd1dull ^ uint64_t(std::strlen(name)) * 0x100000001b3ull};
    bool ok = true;
    for (unsigned trial = 0; trial < trials && ok; ++trial) {
        sim::Machine sm;
        sm.geometry = true, sm.gp_vstride = 8 * 4;
        sm.fallthrough_first = trial & 1;
        sm.tex = hw_tex, sm.tex_user = const_cast<Module*>(&m);
        sm.alloc_temp = prog.alloc_temp, sm.local_bytes = prog.local_bytes;
        sm.cbuf[0].assign(256, 0);
        for (size_t b = 0; b < m.cbufs.size(); ++b) {
            std::vector<uint8_t> bytes(m.cbufs[b].vec4s * 16);
            if (cbufs && cbufs[b].size()) std::memcpy(bytes.data(), cbufs[b].data(), std::min(bytes.size(), cbufs[b].size()));
            sm.cbuf[m.cbufs[b].binding + 1] = bytes;
            im.set_cbuf(m.cbufs[b].binding, bytes.data(), bytes.size());
        }
        for (unsigned l = 0; l < 4; ++l) {
            sm.gp_mem[l].assign(8 * 128, 0x7fbad000u);
            for (unsigned v = 0; v < nv; ++v) sm.attr_in[l][v] = ((v * 5 + l + trial) & 7) * 4; // vertex addresses
        }
        uint32_t inv = ~0u;
        for (size_t i = 0; i < m.inputs.size(); ++i) {
            if (m.inputs[i].sem == Sem::kInvocationId) {
                inv = uint32_t(i);
                continue;
            }
            if (m.inputs[i].sem == Sem::kPrimitiveId) {
                for (unsigned l = 0; l < 4; ++l) {
                    const uint32_t id = rng.next() & 0xffff;
                    sm.attr_in[l][g80::kGpPrimIdWord] = id;
                    im.in(uint32_t(i))->v[0][l] = id;
                }
                continue;
            }
            const G80Io* g = nullptr;
            for (const G80Io& x : prog.inputs)
                if (x.ir_index == i) g = &x;
            for (unsigned v = 0; v < nv; ++v)
                for (unsigned c = 0; c < 4; ++c)
                    for (unsigned l = 0; l < 4; ++l) {
                        uint32_t x = U(rng.f(-2.0f, 2.0f));
                        if (pos_w && c == 3 && m.inputs[i].sem == Sem::kPosition) x = U(rng.f(0.5f, 2.0f)); // well conditioned
                        im.in(uint32_t(i), v)->v[c][l] = x;
                        if (g && ((g->mask >> c) & 1))
                            sm.gp_mem[l][sm.attr_in[l][v] / 4 + (g->slot + popc(g->mask & ((1u << c) - 1))) * 8] = x;
                    }
        }
        GsRec ri{&m, &prog, &im, &sm, {}}, rh{&m, &prog, &im, &sm, {}};
        im.set_emit(gs_emit_ir, &ri);
        sm.emit = gs_emit_hw, sm.emit_user = &rh;
        // the reference runs each invocation on its own, max_vertices apiece, strips ending between them
        uint32_t done = lanes;
        std::vector<GsEv> ref[4];
        for (unsigned r = 0; r < runs; ++r) {
            for (unsigned l = 0; l < 4 && inv != ~0u; ++l) im.in(inv)->v[0][l] = r;
            for (auto& e : ri.ev) e.clear();
            done &= im.run(lanes, false);
            for (unsigned l = 0; l < 4; ++l) {
                for (const GsEv& e : gs_clip(ri.ev[l], m.gs_max_vertices)) ref[l].push_back(e);
                ref[l].push_back(GsEv{true, {}});
            }
        }
        if (!sm.run(prog.code.begin(), prog.code.size(), lanes)) {
            CHECK(false, "%s: sim error: %s at %04x: %016llx", name, sm.error, sm.last_pc, (unsigned long long)sm.last);
            ok = false;
            break;
        }
        CHECK(done == lanes, "%s: interp lanes %x", name, done);
        for (unsigned l = 0; l < 4 && ok; ++l) {
            if (!((lanes >> l) & 1)) continue;
            const std::vector<GsEv> a = gs_strips(ref[l]), b = gs_strips(gs_clip(rh.ev[l], total));
            if (a.size() != b.size()) {
                CHECK(false, "%s trial %u lane %u: %zu events ir, %zu hw", name, trial, l, a.size(), b.size());
                ok = false;
                break;
            }
            for (size_t k = 0; k < a.size() && ok; ++k) {
                if (a[k].end != b[k].end || a[k].v.size() != b[k].v.size()) {
                    CHECK(false, "%s trial %u lane %u: event %zu differs (end %d / %d)", name, trial, l, k, a[k].end, b[k].end);
                    ok = false;
                    break;
                }
                for (size_t j = 0; j < a[k].v.size(); ++j)
                    if (!close_bits(a[k].v[j], b[k].v[j], 2e-4f, false)) {
                        CHECK(false, "%s trial %u lane %u: vertex %zu value %zu ir %08x (%g) hw %08x (%g)", name, trial, l, k, j,
                              a[k].v[j], double(F(a[k].v[j])), b[k].v[j], double(F(b[k].v[j])));
                        ok = false;
                        break;
                    }
            }
        }
    }
    std::printf("  %-26s insns %4u gprs %2u local %4u spills %u%s\n", name, prog.insns, prog.alloc_temp, prog.local_bytes, prog.spills,
                ok ? "" : "  MISMATCH");
    ir::interp::destroy(ip);
    return ok;
}

// Triangles through: position, a scaled varying, the primitive number and a layer per vertex
static Module gs_triangles() {
    Module m;
    m.stage = Stage::kGeometry, m.gs_in = ir::GsPrim::kTriangles, m.gs_out = ir::GsPrim::kTriangles, m.gs_max_vertices = 3;
    const uint32_t ipos = m.input(Sem::kPosition), icol = m.input(Sem::kGeneric, 0), iid = m.input(Sem::kPrimitiveId, 0, Interp::kFlat, 1);
    const uint32_t opos = m.output(Sem::kPosition), ocol = m.output(Sem::kGeneric, 0), oid = m.output(Sem::kPrimitiveId, 0, 1),
                   olayer = m.output(Sem::kLayer, 0, 1);
    const ir::Src k = imm4(m, 0.5f, -1.0f, 2.0f, 1.0f);
    for (uint32_t v = 0; v < 3; ++v) {
        m.emit(Op::kMov, ir::odst(opos), ir::gsrc(v, ipos));
        m.emit(Op::kMul, ir::odst(ocol), ir::gsrc(v, icol, ir::swz(2, 1, 0, 3)), k);
        m.emit(Op::kMov, ir::odst(oid, 1), ir::isrc(iid, ir::swz_rep(0)));
        m.emit(Op::kIAdd, ir::odst(olayer, 1), ir::isrc(iid, ir::swz_rep(0)), immu(m, v, 0, 0, 0));
        m.emit(Op::kEmit);
    }
    m.emit(Op::kEndPrim);
    m.emit(Op::kRet);
    return m;
}

// A strip of four vertices per point; outputs written once stay in place over the emits
static Module gs_point_quad() {
    Module m;
    m.stage = Stage::kGeometry, m.gs_in = ir::GsPrim::kPoints, m.gs_out = ir::GsPrim::kTriangles, m.gs_max_vertices = 4;
    const uint32_t ipos = m.input(Sem::kPosition), isz = m.input(Sem::kPointSize, 0, Interp::kSmooth, 1);
    const uint32_t opos = m.output(Sem::kPosition), otc = m.output(Sem::kTexCoord, 0), ofog = m.output(Sem::kFog, 0, 1);
    const uint32_t t = m.temp();
    m.emit(Op::kMov, ir::odst(ofog, 1), ir::gsrc(0, isz, ir::swz_rep(0)));
    const float off[4][2] = {{-1, -1}, {1, -1}, {-1, 1}, {1, 1}};
    for (uint32_t v = 0; v < 4; ++v) {
        m.emit(Op::kMad, ir::rdst(t, 0x3), imm4(m, off[v][0], off[v][1], 0, 0), ir::gsrc(0, isz, ir::swz_rep(0)), ir::gsrc(0, ipos));
        m.emit(Op::kMov, ir::odst(opos, 0x3), ir::rsrc(t));
        m.emit(Op::kMov, ir::odst(opos, 0xc), ir::gsrc(0, ipos));
        m.emit(Op::kMov, ir::odst(otc, 0x3), imm4(m, off[v][0] * 0.5f + 0.5f, off[v][1] * 0.5f + 0.5f, 0, 0));
        m.emit(Op::kEmit);
    }
    m.emit(Op::kRet);
    return m;
}

// Vertices by a relative index in a loop past the primitive (reads 0), a divergent extra vertex and restarts
static Module gs_adjacency_loop(ir::GsPrim in, unsigned count) {
    Module m;
    m.stage = Stage::kGeometry, m.gs_in = in, m.gs_out = ir::GsPrim::kLines, m.gs_max_vertices = 16;
    const uint32_t ipos = m.input(Sem::kPosition), icol = m.input(Sem::kColor, 0, Interp::kSmooth, 0x7);
    const uint32_t opos = m.output(Sem::kPosition), ocol = m.output(Sem::kColor, 0);
    const uint32_t i = m.temp(), c = m.temp();
    m.emit(Op::kMov, ir::rdst(i, 1), immu(m, 0, 0, 0, 0));
    m.emit(Op::kLoop);
    m.emit(Op::kIGe, ir::rdst(c, 1), ir::rsrc(i, ir::swz_rep(0)), immu(m, count, 0, 0, 0));
    m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(0)));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    ir::Src p = ir::gsrc(0, ipos), col = ir::gsrc(1, icol, ir::swz(0, 1, 2, 2));
    p.rel = i, p.rel_comp = 0;
    col.rel = i, col.rel_comp = 0; // vertex 1 + i
    m.emit(Op::kMov, ir::odst(opos), p);
    m.emit(Op::kMov, ir::odst(ocol), col);
    m.emit(Op::kEmit);
    m.emit(Op::kSlt, ir::rdst(c, 1), ir::gsrc(0, ipos, ir::swz_rep(0)), imm4(m, 0, 0, 0, 0));
    m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(0)));
    m.emit(Op::kAdd, ir::odst(opos, 0x1), p, imm4(m, 1, 0, 0, 0));
    m.emit(Op::kMov, ir::odst(ocol), imm4(m, 0.25f, 0.5f, 0.75f, 1));
    m.emit(Op::kEmit);
    m.emit(Op::kEndPrim);
    m.emit(Op::kEndIf);
    m.emit(Op::kIAdd, ir::rdst(i, 1), ir::rsrc(i, ir::swz_rep(0)), immu(m, 1, 0, 0, 0));
    m.emit(Op::kEndLoop);
    m.emit(Op::kEndPrim);
    m.emit(Op::kRet);
    return m;
}

// Vertex addresses across divergent paths: the arms read different vertices, the join the else arm's one
static Module gs_branches() {
    Module m;
    m.stage = Stage::kGeometry, m.gs_in = ir::GsPrim::kTriangles, m.gs_out = ir::GsPrim::kPoints, m.gs_max_vertices = 2;
    const uint32_t ipos = m.input(Sem::kPosition), icol = m.input(Sem::kGeneric, 3);
    const uint32_t opos = m.output(Sem::kPosition), ocol = m.output(Sem::kGeneric, 3);
    const uint32_t c = m.temp();
    m.emit(Op::kMov, ir::odst(opos), ir::gsrc(2, ipos));
    m.emit(Op::kSlt, ir::rdst(c, 1), ir::gsrc(0, icol, ir::swz_rep(0)), imm4(m, 0, 0, 0, 0));
    m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(0)));
    m.emit(Op::kMov, ir::odst(ocol, 0x3), ir::gsrc(1, icol));
    m.emit(Op::kElse);
    m.emit(Op::kMov, ir::odst(ocol, 0x3), ir::gsrc(2, icol, ir::swz(1, 0, 2, 3)));
    m.emit(Op::kEndIf);
    m.emit(Op::kMov, ir::odst(ocol, 0xc), ir::gsrc(2, icol));
    m.emit(Op::kEmit);
    m.emit(Op::kAdd, ir::odst(opos), ir::gsrc(2, ipos), ir::gsrc(2, icol));
    m.emit(Op::kEmit);
    m.emit(Op::kRet);
    return m;
}

// gs_invocations runs: the invocation number in a varying and a layer, an early return in a loop for some runs
static Module gs_invocations(uint8_t runs, uint16_t max, bool ret_in_loop) {
    Module m;
    m.stage = Stage::kGeometry, m.gs_in = ir::GsPrim::kTriangles, m.gs_out = ir::GsPrim::kTriangles, m.gs_max_vertices = max;
    m.gs_invocations = runs;
    const uint32_t ipos = m.input(Sem::kPosition), iinv = m.input(Sem::kInvocationId, 0, Interp::kFlat, 1);
    const uint32_t opos = m.output(Sem::kPosition), ocol = m.output(Sem::kGeneric, 0), olayer = m.output(Sem::kLayer, 0, 1);
    const uint32_t i = m.temp(), c = m.temp();
    m.emit(Op::kMov, ir::rdst(i, 1), immu(m, 0, 0, 0, 0));
    m.emit(Op::kLoop);
    m.emit(Op::kIGe, ir::rdst(c, 1), ir::rsrc(i, ir::swz_rep(0)), immu(m, 3, 0, 0, 0));
    m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(0)));
    m.emit(Op::kBreak);
    m.emit(Op::kEndIf);
    if (ret_in_loop) { // odd invocations stop after their second vertex
        m.emit(Op::kAnd, ir::rdst(c, 1), ir::isrc(iinv, ir::swz_rep(0)), immu(m, 1, 0, 0, 0));
        m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(0)));
        m.emit(Op::kIEq, ir::rdst(c, 1), ir::rsrc(i, ir::swz_rep(0)), immu(m, 2, 0, 0, 0));
        m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(0)));
        m.emit(Op::kRet);
        m.emit(Op::kEndIf);
        m.emit(Op::kEndIf);
    }
    ir::Src p = ir::gsrc(0, ipos);
    p.rel = i, p.rel_comp = 0;
    m.emit(Op::kMov, ir::odst(opos), p);
    m.emit(Op::kI2F, ir::rdst(c, 1), ir::isrc(iinv, ir::swz_rep(0)));
    m.emit(Op::kAdd, ir::odst(ocol), p, ir::rsrc(c, ir::swz_rep(0)));
    m.emit(Op::kIMul, ir::odst(olayer, 1), ir::isrc(iinv, ir::swz_rep(0)), immu(m, 3, 0, 0, 0));
    m.emit(Op::kEmit);
    m.emit(Op::kIAdd, ir::rdst(i, 1), ir::rsrc(i, ir::swz_rep(0)), immu(m, 1, 0, 0, 0));
    m.emit(Op::kEndLoop);
    if (!ret_in_loop) { // a top-level return: invocation 2 adds nothing past this point
        m.emit(Op::kIEq, ir::rdst(c, 1), ir::isrc(iinv, ir::swz_rep(0)), immu(m, 2, 0, 0, 0));
        m.emit(Op::kIf, {}, ir::rsrc(c, ir::swz_rep(0)));
        m.emit(Op::kRet);
        m.emit(Op::kEndIf);
        m.emit(Op::kEndPrim);
        m.emit(Op::kMov, ir::odst(opos), ir::gsrc(2, ipos));
        m.emit(Op::kEmit);
    }
    m.emit(Op::kRet);
    return m;
}

// max_vertices 0: every vertex dropped
static Module gs_none() {
    Module m;
    m.stage = Stage::kGeometry, m.gs_in = ir::GsPrim::kLines, m.gs_out = ir::GsPrim::kPoints, m.gs_max_vertices = 0;
    const uint32_t ipos = m.input(Sem::kPosition), opos = m.output(Sem::kPosition);
    m.emit(Op::kMov, ir::odst(opos), ir::gsrc(1, ipos));
    m.emit(Op::kEmit);
    m.emit(Op::kRet);
    return m;
}

static void glsl_gs(const char* name, const char* vs, const char* gs, const char* fs, bool shader5 = false) {
    namespace sl = gpu::shader::glsl;
    sl::Options so;
    so.max_version = 150, so.gpu_shader5 = shader5;
    sl::Shader a, b, c;
    sl::Program p;
    const bool ok = sl::compile(Stage::kVertex, vs, std::strlen(vs), so, a) && sl::compile(Stage::kGeometry, gs, std::strlen(gs), so, c) &&
                    sl::compile(Stage::kFragment, fs, std::strlen(fs), so, b) &&
                    sl::link(a, b, nullptr, 0, p, nullptr, 0, {}, &c);
    CHECK(ok, "%s: GLSL build failed: %s%s", name, c.log.size() ? c.log.data() : "", p.log.size() ? p.log.data() : "");
    if (!ok) return;
    std::vector<uint8_t> cb[16];
    for (size_t b2 = 0; b2 < p.gs.cbufs.size() && b2 < 16; ++b2) {
        cb[b2].resize(p.gs.cbufs[b2].vec4s * 16);
        for (size_t k = 0; k < cb[b2].size(); ++k) cb[b2][k] = uint8_t(0x3f * (k % 4 == 3));
    }
    gs_diff_run(name, p.gs, 6, 0xf, cb);
}

// Antialiased line quads: the geometry program's four vertices and the coverage variant of a fragment program
static void line_aa_emit(void* u, uint32_t lanes, bool end, uint32_t) {
    auto& r = *static_cast<std::pair<ir::interp::Machine*, std::vector<std::vector<float>>*>*>(u);
    if (end || !(lanes & 1)) return;
    std::vector<float> v;
    for (uint32_t o = 0; o < 4; ++o)
        for (unsigned c = 0; c < 4; ++c) v.push_back(F(r.first->out(o)->v[c][0]));
    r.second->push_back(v);
}

static void line_aa_checks() {
    std::printf("antialiased lines:\n");
    gpu::Vec<ir::Io> vs;
    vs.push({Sem::kPosition, 0, Interp::kSmooth, false, 0xf, false});
    vs.push({Sem::kGeneric, 0, Interp::kSmooth, false, 0xf, false});
    vs.push({Sem::kColor, 0, Interp::kSmooth, false, 0xf, false});
    vs.push({Sem::kPointSize, 0, Interp::kSmooth, false, 0x1, false});
    Module gs;
    CHECK(gpu::core::util::line_aa_gs(vs, 1u << 2, false, gs), "line_aa_gs builds");
    std::vector<uint8_t> cb[16];
    uint32_t w[8];
    gpu::core::util::line_aa_params(100.0f, -100.0f, 3.0f, true, 8, 0x5555, w);
    cb[0].assign(reinterpret_cast<uint8_t*>(w), reinterpret_cast<uint8_t*>(w) + sizeof(w));
    gs_diff_run("line_aa_gs", gs, 8, 0xf, cb, G80Options{}, true);
    // a segment 50 pixels long, then one in perspective (w 1 to 2)
    const float ends[2][2][4] = {{{-0.5f, 0.1f, 0.2f, 1.0f}, {0.5f, 0.1f, 0.4f, 1.0f}}, {{-0.5f, 0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f, 2.0f}}};
    for (unsigned k = 0; k < 2; ++k) {
        ir::interp::Program* ip = ir::interp::create(gs);
        ir::interp::Machine im;
        if (!ip || !im.bind(ip)) {
            CHECK(false, "line_aa_gs interp bind");
            return;
        }
        im.set_cbuf(0, cb[0].data(), cb[0].size());
        const float var[2][4] = {{0.0f, 1.0f, 2.0f, 3.0f}, {1.0f, 3.0f, 5.0f, 7.0f}}, col[2][4] = {{1, 0, 0, 1}, {0, 1, 0, 1}};
        for (unsigned v = 0; v < 2; ++v)
            for (unsigned c = 0; c < 4; ++c) {
                im.in(0, v)->v[c][0] = U(ends[k][v][c]);
                im.in(1, v)->v[c][0] = U(var[v][c]);
                im.in(2, v)->v[c][0] = U(col[v][c]);
            }
        std::vector<std::vector<float>> out;
        std::pair<ir::interp::Machine*, std::vector<std::vector<float>>*> rec{&im, &out};
        im.set_emit(line_aa_emit, &rec);
        CHECK(im.run(1, false) == 1 && out.size() == 4, "line_aa_gs %u: %zu vertices", k, out.size());
        if (out.size() != 4) continue;
        const float w0 = ends[k][0][3], w1 = ends[k][1][3];
        const float x0 = ends[k][0][0] / w0 * 50.0f, x1 = ends[k][1][0] / w1 * 50.0f, len = x1 - x0;
        for (unsigned i = 0; i < 4; ++i) {
            const std::vector<float>& o = out[i];
            const bool end = i >= 2, side = i & 1;
            // window position one pixel beyond the end, 2.5 pixels (half width + 1) to the side
            const float wx = o[0] / o[3] * 50.0f, wy = o[1] / o[3] * 50.0f;
            const float ex = end ? x1 + 1.0f : x0 - 1.0f, ey = (k ? 0.0f : 5.0f) + (side ? 2.5f : -2.5f);
            CHECK(std::fabs(wx - ex) < 1e-3f && std::fabs(wy - ey) < 1e-3f, "line_aa_gs %u vertex %u at %g %g, not %g %g", k, i, wx, wy, ex, ey);
            // varyings perspective-correct at that window parameter u, the colour flat from the last vertex
            const float u = end ? 1.0f + 1.0f / len : -1.0f / len;
            const float iw = (1.0f - u) / w0 + u / w1;
            for (unsigned c = 0; c < 4; ++c) {
                const float want = ((1.0f - u) * var[0][c] / w0 + u * var[1][c] / w1) / iw;
                CHECK(std::fabs(o[4 + c] - want) < 1e-4f * (1.0f + std::fabs(want)), "line_aa_gs %u vertex %u varying %u %g, not %g", k, i, c,
                      o[4 + c], want);
                CHECK(o[8 + c] == col[1][c], "line_aa_gs %u vertex %u flat colour", k, i);
            }
            CHECK(std::fabs(1.0f / o[3] - iw) < 1e-5f, "line_aa_gs %u vertex %u 1 / w %g, not %g", k, i, 1.0f / o[3], iw);
            const float lv[4] = {side ? 2.5f : -2.5f, end ? len + 1.0f : -1.0f, len, 1.5f};
            for (unsigned c = 0; c < 4; ++c)
                CHECK(std::fabs(o[12 + c] - lv[c]) < 1e-3f, "line_aa_gs %u vertex %u line varying %u %g, not %g", k, i, c, o[12 + c], lv[c]);
        }
        ir::interp::destroy(ip);
    }
    // entirely behind the eye: nothing; half behind: the visible part only
    {
        ir::interp::Program* ip = ir::interp::create(gs);
        ir::interp::Machine im;
        CHECK(ip && im.bind(ip), "line_aa_gs interp bind");
        if (!ip) return;
        im.set_cbuf(0, cb[0].data(), cb[0].size());
        const float p[3][2][4] = {{{0, 0, 0, -1}, {1, 0, 0, -2}}, {{0, 0, 0, 1}, {1, 0, 0, -1}}, {{0.2f, 0.2f, 0, 1}, {0.2f, 0.2f, 0, 1}}};
        const size_t want[3] = {0, 4, 0};
        for (unsigned k = 0; k < 3; ++k) {
            for (unsigned v = 0; v < 2; ++v)
                for (unsigned c = 0; c < 4; ++c) im.in(0, v)->v[c][0] = U(p[k][v][c]);
            std::vector<std::vector<float>> out;
            std::pair<ir::interp::Machine*, std::vector<std::vector<float>>*> rec{&im, &out};
            im.set_emit(line_aa_emit, &rec);
            im.run(1, false);
            bool fin = true;
            for (const auto& o : out) fin = fin && o[3] > 0 && std::isfinite(o[0]) && std::isfinite(o[1]);
            CHECK(out.size() == want[k] && fin, "line_aa_gs clip case %u: %zu vertices", k, out.size());
        }
        ir::interp::destroy(ip);
    }
    // fragment variant: colour (0.5, 0.5, 0.5, 1) with the alpha times the coverage
    Module fs;
    fs.stage = Stage::kFragment;
    const uint32_t ff = fs.input(Sem::kFrontFace, 0, Interp::kFlat, 1), oc = fs.output(Sem::kColor, 0);
    const uint32_t t = fs.temp();
    fs.emit(Op::kMov, ir::rdst(t), imm4(fs, 0.5f, 0.5f, 0.5f, 1.0f));
    fs.emit(Op::kIf, {}, ir::isrc(ff, ir::swz_rep(0)));
    fs.emit(Op::kMov, ir::odst(oc), ir::rsrc(t));
    fs.emit(Op::kRet);
    fs.emit(Op::kEndIf);
    fs.emit(Op::kMov, ir::odst(oc), imm4(fs, 0, 0, 0, 0));
    fs.emit(Op::kRet);
    Module fv;
    uint16_t b = 0;
    CHECK(gpu::core::util::line_aa_fs(fs, fv, &b) && b == 0, "line_aa_fs builds, binding %u", b);
    const char* err = nullptr;
    CHECK(ir::validate(fv, &err), "line_aa_fs valid: %s", err ? err : "");
    RunOpts o;
    std::vector<uint8_t> fcb[16];
    fcb[0] = cb[0];
    diff_run("line_aa_fs", fv, gen_default, 16, o, fcb);
    uint32_t lv = 0;
    for (uint32_t i = 0; i < fv.inputs.size(); ++i)
        if (fv.inputs[i].sem == Sem::kGeneric && fv.inputs[i].index == gpu::core::util::kLineVarying) lv = i;
    ir::interp::Program* ip = ir::interp::create(fv);
    ir::interp::Machine im;
    CHECK(ip && im.bind(ip), "line_aa_fs interp bind");
    if (!ip) return;
    // piglit line-smooth-stipple: pattern 0x5555, factor 8, width 3, alpha as stipple_pattern(along - 4)
    auto pig = [](float c) {
        c -= std::floor(c / 16.0f) * 16.0f;
        return std::min(std::max(std::fabs(c - 8.0f) - 3.5f, 0.0f), 1.0f);
    };
    for (float s = 0.5f; s < 64.0f; s += 0.75f)
        for (float a : {0.0f, 1.0f, 1.25f, 2.0f}) {
            im.set_cbuf(b, fcb[0].data(), fcb[0].size());
            const float in[4] = {a, s, 100.0f, 1.5f};
            for (unsigned c = 0; c < 4; ++c) im.in(lv)->v[c][0] = U(in[c]);
            im.in(0)->v[0][0] = 0; // front facing false reads true
            im.run(1, false);
            const float ca = std::min(std::max(std::min(a + 0.5f, 1.5f) - std::max(a - 0.5f, -1.5f), 0.0f), 1.0f);
            const float want = ca * pig(s - 4.0f + 0.5f - 0.5f);
            const float got = F(im.out(0)->v[3][0]);
            CHECK(std::fabs(got - want) < 1e-5f && F(im.out(0)->v[0][0]) == 0.5f, "line_aa_fs at %g %g: alpha %g, not %g", a, s, got,
                  want);
        }
    // piglit line-smooth-coverage: four quarter-pixel segments sum to full coverage, without stipple
    gpu::core::util::line_aa_params(100.0f, 100.0f, 3.0f, false, 1, 0, w);
    im.set_cbuf(b, reinterpret_cast<uint8_t*>(w), sizeof(w));
    float sum = 0;
    for (unsigned k = 0; k < 4; ++k) {
        const float in[4] = {0.0f, 0.5f - 0.25f * float(k), 0.25f, 1.5f};
        for (unsigned c = 0; c < 4; ++c) im.in(lv)->v[c][0] = U(in[c]);
        im.run(1, false);
        sum += F(im.out(0)->v[3][0]);
    }
    CHECK(std::fabs(sum - 1.0f) < 1e-5f, "line_aa_fs: quarter segments cover %g", sum);
    ir::interp::destroy(ip);
}

static void gs_checks() {
    std::printf("geometry programs:\n");
    gs_diff_run("gs_triangles", gs_triangles(), 6);
    gs_diff_run("gs_point_quad", gs_point_quad(), 6);
    gs_diff_run("gs_lines_adj_loop", gs_adjacency_loop(ir::GsPrim::kLinesAdj, 6), 8);
    gs_diff_run("gs_tris_adj_loop", gs_adjacency_loop(ir::GsPrim::kTrianglesAdj, 5), 8, 0x5);
    gs_diff_run("gs_branches", gs_branches(), 8);
    gs_diff_run("gs_none", gs_none(), 2);
    gs_diff_run("gs_invocations_2", gs_invocations(2, 4, false), 6);
    gs_diff_run("gs_invocations_32", gs_invocations(32, 4, false), 4);
    gs_diff_run("gs_invocations_ret", gs_invocations(5, 3, true), 6, 0xb);
    {   // invocations x max_vertices past the 1024 vertex output: refused with the reason
        G80Program p;
        const char* err = nullptr;
        const bool ok = g80_compile(gs_invocations(32, 33, false), G80Options{}, p, &err);
        CHECK(!ok && err && std::strstr(err, "invocations"), "gs_invocations: 32 x 33 vertices refused (%s)", err ? err : "accepted");
        CHECK(g80_compile(gs_invocations(32, 32, false), G80Options{}, p, &err) && p.gp_vertices == 1024,
              "gs_invocations: 32 x 32 vertices fit");
    }
    {   // the primitive number and layer reach the fragment program as flat interpolants
        Module m;
        m.stage = Stage::kFragment;
        const uint32_t id = m.input(Sem::kPrimitiveId, 0, Interp::kFlat, 1), layer = m.input(Sem::kLayer, 0, Interp::kFlat, 1),
                       tc = m.input(Sem::kTexCoord, 0);
        const uint32_t out = m.output(Sem::kColor, 0);
        m.emit(Op::kI2F, ir::odst(out, 0x1), ir::isrc(id, ir::swz_rep(0)));
        m.emit(Op::kI2F, ir::odst(out, 0x2), ir::isrc(layer, ir::swz_rep(0)));
        m.emit(Op::kMov, ir::odst(out, 0xc), ir::isrc(tc));
        G80Program fp;
        RunOpts o;
        diff_run("fp_primid_layer", m, gen_default, 4, o, nullptr, &fp);
        bool flat = fp.inputs.size() == 3;
        for (const G80Io& g : fp.inputs) flat = flat && (g.flat == (g.ir_index != tc)) && (g.ir_index == tc ? g.mask == 0xc : g.mask == 1);
        CHECK(flat && fp.builtin_en == 0x100, "fp_primid_layer: flat slots and the primitive id enable");
    }
    G80Program p;
    const char* err = nullptr;
    CHECK(g80_compile(gs_triangles(), G80Options{}, p, &err) && p.inputs.size() == 2 && p.builtin_en == 0x100 &&
              p.inputs[0].slot == 0 && p.inputs[0].mask == 0xf && p.inputs[1].slot == 4 && p.result_count == 10,
          "gs_triangles: input slots, primitive id enable, result count");
    const char* vs = "#version 150\nin vec4 pos; out vec4 vcol; void main() { gl_Position = pos; vcol = pos.yxwz; }\n";
    const char* fs = "#version 150\nin vec4 col; out vec4 o; void main() { o = col; }\n";
    glsl_gs("glsl_gs_quad", vs,
            "#version 150\nlayout(points) in; layout(triangle_strip, max_vertices = 4) out;\n"
            "uniform vec2 size; in vec4 vcol[]; out vec4 col;\n"
            "void main() { for (int i = 0; i < 4; ++i) { gl_Position = gl_in[0].gl_Position + vec4((vec2(i & 1, i >> 1) - 0.5) * size, 0, 0);\n"
            "  col = vcol[0]; EmitVertex(); } EndPrimitive(); }\n", fs);
    glsl_gs("glsl_gs_prim", vs,
            "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out; in vec4 vcol[]; out vec4 col;\n"
            "void main() { for (int i = 0; i < 3; ++i) { gl_Position = gl_in[i].gl_Position;\n"
            "  col = gl_PrimitiveIDIn == 0 ? vec4(7, -3, 0, 1) : vcol[2 - i]; EmitVertex(); } }\n", fs);
    glsl_gs("glsl_gs_adj", vs,
            "#version 150\nlayout(lines_adjacency) in; layout(points, max_vertices = 1) out; in vec4 vcol[4]; out vec4 col;\n"
            "void main() { gl_Position = vec4(0, 0, 0, 1); col = vec4(gl_in[0].gl_Position.x, gl_in[1].gl_Position.x,\n"
            "  gl_in[2].gl_Position.x, vcol[3].w); EmitVertex(); }\n", fs);
    {   // gl_ClipDistance copied through as an array, read back by the fragment shader (piglit clip-distance-bulk-copy)
        const char* cvs = "#version 150\nin vec4 vertex; in float offset; out float offset_to_gs;\n"
                          "out gl_PerVertex { vec4 gl_Position; float gl_ClipDistance[8]; };\n"
                          "void main() { gl_Position = vertex; offset_to_gs = offset; for (int i = 0; i < 8; i++) gl_ClipDistance[i] = offset + float(i); }\n";
        const char* cfs = "#version 150\nin float gl_ClipDistance[8]; in float offset_to_fs; out vec4 o;\n"
                          "void main() { o = vec4(gl_ClipDistance[0], gl_ClipDistance[7], offset_to_fs, 1); }\n";
        glsl_gs("glsl_gs_clip_bulk", cvs,
                "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out;\n"
                "in float offset_to_gs[3]; out float offset_to_fs;\n"
                "in gl_PerVertex { vec4 gl_Position; float gl_ClipDistance[8]; } gl_in[];\n"
                "out gl_PerVertex { vec4 gl_Position; float gl_ClipDistance[8]; };\n"
                "void main() { for (int i = 0; i < 3; i++) { gl_Position = gl_in[i].gl_Position;\n"
                "  gl_ClipDistance = gl_in[i].gl_ClipDistance; offset_to_fs = offset_to_gs[i]; EmitVertex(); } }\n", cfs);
        glsl_gs("glsl_gs_clip_items", cvs,
                "#version 150\nlayout(triangles) in; layout(triangle_strip, max_vertices = 3) out;\n"
                "in float offset_to_gs[3]; out float offset_to_fs;\n"
                "in gl_PerVertex { vec4 gl_Position; float gl_ClipDistance[8]; } gl_in[];\n"
                "out gl_PerVertex { vec4 gl_Position; float gl_ClipDistance[8]; };\n"
                "void main() { for (int i = 0; i < 3; i++) { gl_Position = gl_in[i].gl_Position;\n"
                "  for (int j = 0; j < 8; j++) gl_ClipDistance[j] = gl_in[i].gl_ClipDistance[j];\n"
                "  offset_to_fs = offset_to_gs[i]; EmitVertex(); } }\n", cfs);
    }
    // gl_InvocationID of a single invocation is 0 (piglit arb_gpu_shader5 invocation-id-without-qualifier)
    glsl_gs("glsl_gs_invocation_id", "#version 150\nvoid main() {}\n",
            "#version 150\n#extension GL_ARB_gpu_shader5 : require\nlayout(points) in; layout(triangle_strip, max_vertices = 4) out;\n"
            "void main() { if (gl_InvocationID == 0) { for (int i = 0; i < 4; ++i) {\n"
            "  gl_Position = vec4(float(i & 1) * 2.0 - 1.0, float(i >> 1) * 2.0 - 1.0, 0, 1); EmitVertex(); } EndPrimitive(); } }\n",
            "#version 150\nout vec4 o;\nvoid main() { o = vec4(0, 1, 0, 1); }\n", true);
    glsl_gs("glsl_gs_amp", vs,
            "#version 150\nlayout(points) in; layout(triangle_strip, max_vertices = 8) out; in vec4 vcol[]; out vec4 col;\n"
            "void main() { for (int i = 0; i < 8; ++i) { gl_Position = vec4(i); col = vcol[0] * float(i);\n"
            "  EmitVertex(); if (i == 3) EndPrimitive(); } }\n", fs);
}

// Feature of the record that nv-tesla's pipe_caps() does not advertise, so gpu-srv never hands it to g80_compile
static const char* not_advertised(const Module& m) {
    if (ir::double_ops(m)) return "doubles";
    const bool gfx = m.stage != Stage::kCompute;
    for (const ir::Inst& i : m.code) {
        if (i.op == Op::kVoteAny) return "group vote";
        if (i.op == Op::kInterpC || i.op == Op::kInterpS || i.op == Op::kInterpO) return "sample shading";
        if (gfx && (i.op == Op::kLdImg || i.op == Op::kStImg || i.op == Op::kAtomImg)) return "images outside compute";
        if (gfx && (i.op == Op::kStG || i.op == Op::kAtomG)) return "storage stores outside compute";
    }
    if (m.stage == Stage::kFragment)
        for (const ir::Io& io : m.inputs) {
            if (io.sem == Sem::kHelper) return "helper input";
            if (io.sample || io.sem == Sem::kSampleId || io.sem == Sem::kSamplePos || io.sem == Sem::kSampleMask)
                return "sample shading";
        }
    return nullptr;
}

// Records of the piglit host harness (tmp/piglit-host/ir_dump.cc): each drawn stage with the constants it ran
// with, compiled and compared against the IR interpreter on random inputs
// As nv-tesla lower_tex with seamless filtering off: explicit gradients take txl, shadow cube maps keep txd
static const char* cube_lower(const Module& m, Module& low) {
    uint8_t gunit[32] = {}, sunit[32];
    uint32_t used = 0, bnd = 0;
    for (const auto& sp : m.samplers) used |= 1u << sp.unit;
    for (const auto& c : m.cbufs) bnd = c.binding >= bnd ? c.binding + 1u : bnd;
    uint8_t f = 0;
    while (used >> f & 1) ++f;
    for (uint8_t& u : sunit) u = f;
    if (!ir::lower_gather_lodq(m, gunit, uint16_t(bnd), low, sunit)) return "lowering failed";
    for (const auto& in : low.code)
        if (in.op == Op::kTxd && in.target == TexTarget::kCube) return "cube txd left after lowering";
    return nullptr;
}

// textureGrad on two shadow cube maps after the cube lowering (piglit tex-miplevel-selection textureGrad CubeShadow):
// the per lane quads of both lookups next to the seamless filter code, against the interpreter
static void glsl_cube_grad_shadow() {
    namespace sl = gpu::shader::glsl;
    static const char kVs[] = "#version 130\nin vec4 p; out vec4 tc; void main() { gl_Position = p; tc = p; }\n";
    static const char kFs[] = "#version 130\nin vec4 tc; uniform samplerCubeShadow a, b; uniform vec3 dx = vec3(0.01, 0.02, 0.0), dy = vec3(0.0, 0.01, 0.03);\n"
                              "void main() { gl_FragColor = vec4(textureGrad(a, tc - vec4(0.1), dx, dy) * textureGrad(b, tc + vec4(0.1), dx, dy)); }\n";
    sl::Options so;
    so.max_version = 130;
    sl::Shader va, fa;
    sl::Program p;
    const bool ok = sl::compile(Stage::kVertex, kVs, sizeof(kVs) - 1, so, va) && sl::compile(Stage::kFragment, kFs, sizeof(kFs) - 1, so, fa) &&
                    sl::link(va, fa, nullptr, 0, p);
    CHECK(ok, "cube_grad_shadow: GLSL build failed: %s%s", fa.log.size() ? fa.log.data() : "", p.log.size() ? p.log.data() : "");
    if (!ok) return;
    Module low;
    const char* e = cube_lower(p.fs, low);
    CHECK(!e, "cube_grad_shadow: %s", e ? e : "");
    if (e) return;
    std::vector<uint8_t> cb[16];
    cb[0].assign(p.defaults[1].size() * 4, 0);
    if (p.defaults[1].size()) std::memcpy(cb[0].data(), p.defaults[1].data(), cb[0].size());
    for (size_t k = 1; k < low.cbufs.size() && k < 16; ++k) cb[k].assign(4096, 0); // unit parameters: seamless filtering off
    RunOpts o;
    o.cg.max_local_bytes = kG80LocalMax, o.rel = 1e-3f;
    diff_run("cube_grad_shadow", low, gen_default, 2, o, cb);
}

static int ir_files(int n, char** paths) {
    unsigned pass = 0, refused = 0, skipped = 0, unadvertised = 0, failed = 0;
    for (int i = 0; i < n; ++i) {
        std::vector<uint8_t> r;
        if (FILE* f = std::fopen(paths[i], "rb")) {
            for (int c; (c = std::fgetc(f)) != EOF;) r.push_back(uint8_t(c));
            std::fclose(f);
        }
        size_t pos = 4;
        auto rd = [&]() -> uint32_t {
            uint32_t v = 0;
            if (pos + 4 <= r.size()) std::memcpy(&v, r.data() + pos, 4);
            pos += 4;
            return v;
        };
        const char* name = std::strrchr(paths[i], '/') ? std::strrchr(paths[i], '/') + 1 : paths[i];
        if (r.size() < 12 || std::memcmp(r.data(), "KIRD", 4)) {
            std::printf("  %s: not a record\n", name);
            ++failed;
            continue;
        }
        rd();
        const uint32_t nw = rd();
        Module m;
        const char* err = nullptr;
        if (pos + nw > r.size() || !ir::deserialize(r.data() + pos, nw, m, &err)) {
            std::printf("  %s: IR: %s\n", name, err ? err : "truncated");
            ++failed;
            continue;
        }
        pos += nw;
        std::vector<uint8_t> cb[16];
        for (uint32_t k = rd(), j = 0; j < k && pos <= r.size(); ++j) {
            const uint32_t binding = rd(), bytes = rd();
            for (size_t b = 0; b < m.cbufs.size() && b < 16; ++b)
                if (m.cbufs[b].binding == binding && pos + bytes <= r.size()) cb[b].assign(r.data() + pos, r.data() + pos + bytes);
            pos += bytes;
        }
        if (const char* f = not_advertised(m)) {
            std::printf("  %s: skipped: not advertised (%s)\n", name, f);
            ++unadvertised;
            continue;
        }
        // the driver rewrites these before g80_compile (nv-tesla pipe.cc lower_tex)
        if (m.stage == Stage::kCompute || ir::has_gather_lodq(m) || (ir::has_cube_filtering(m) && !std::getenv("G80_CUBE"))) {
            ++skipped;
            continue;
        }
        if (ir::has_cube_filtering(m)) {
            Module low;
            if (const char* e = cube_lower(m, low)) { std::printf("  %s: %s\n", name, e); ++failed; continue; }
            m = std::move(low);
        }
        G80Options co;
        co.max_local_bytes = kG80LocalMax;
        co.color0_broadcast = m.stage == Stage::kFragment && m.color0_all;
        G80Program prog;
        if (!g80_compile(m, co, prog, &err)) {
            std::printf("  %s: refused: %s\n", name, err ? err : "?");
            ++refused;
            continue;
        }
        const int before = g_fail;
        RunOpts o;
        o.cg = co, o.quiet = true, o.rel = 1e-3f;
        const bool ok = m.stage == Stage::kGeometry ? gs_diff_run(name, m, 6, 0xf, cb, co) : diff_run(name, m, gen_default, 6, o, cb);
        ok && g_fail == before ? ++pass : ++failed;
    }
    std::printf("%u records: %u pass, %u failed, %u refused, %u skipped (driver lowering or compute), %u not advertised\n",
                unsigned(n), pass, failed, refused, skipped, unadvertised);
    return failed || refused ? 1 : 0;
}

int main(int argc, char** argv) {
    if (argc > 1 && !std::strcmp(argv[1], "--ir")) return ir_files(argc - 2, argv + 2);
    golden_checks();
    early_tex_checks();
    nested_input_checks();
    api_checks();
    RunOpts o;
    std::vector<uint8_t> cb[16];

    std::printf("differential runs:\n");
    glsl_cases::run();
    glsl330_checks();
    glsl_cube_grad_shadow();
    glsl_fp("glsl_swizzled_writemask", "void main() { gl_FragColor.bg = vec2(1.0, 0.5); gl_FragColor.ar = vec2(0.25, 0.75); }\n",
            {0.75f, 0.5f, 1.0f, 0.25f});
    glsl_fp("glsl_const_vec4", "#version 120\nvoid main() { const float a = cos(0.785398163397448); const float b = cos(0.0);\n"
            "const float c = cos(-1.0471975511966); gl_FragColor = vec4(a, b, c, 1.0); }\n", {0.707107f, 1.0f, 0.5f, 1.0f});
    glsl_fp("glsl_const_vec2_offset", "#version 120\nvoid main() { const float x = min(0.25, 0.5); const vec2 v = min(vec2(0.25, 0.7), 0.5);\n"
            "gl_FragColor = vec4(x, v, 1.0); }\n", {0.25f, 0.25f, 0.5f, 1.0f});
    // packed uniforms: b c0.xyz, a c0.w, c c1.xy, d c1.z, i c1.w
    glsl_fp("glsl_packed_uniforms", "#version 120\nuniform float a = 0.25;\nuniform vec3 b = vec3(0.5, 0.75, 1.0);\n"
            "uniform vec2 c = vec2(2.0, 3.0);\nuniform float d = 4.0;\nuniform int i = 1;\n"
            "void main() { gl_FragColor = vec4(b[i] + b.z, a, c.y * d, c.x + float(i)); }\n", {1.75f, 0.25f, 12.0f, 3.0f});
    gen_cbuf_alu(cb);
    std::vector<uint8_t> cbt[16];
    {
        float v[32];
        for (unsigned k = 0; k < 32; ++k) v[k] = 0.1f * float(k) - 1.0f;
        cbt[0].assign(sizeof(v), 0);
        std::memcpy(cbt[0].data(), v, sizeof(v));
    }
    diff_run("vp_transform", vp_transform(), gen_default, 24, o, cbt);
    {
        std::vector<uint8_t> cl[16];
        const float v[16] = {0.3f, 0.5f, 0.8f, 0, 0.2f, 0.3f, 0.4f, 1, 0.05f, 0.05f, 0.1f, 0, 0.9f, 0.8f, 0.7f, 12};
        cl[0].assign(sizeof(v), 0);
        std::memcpy(cl[0].data(), v, sizeof(v));
        RunOpts lo = o;
        lo.rel = 2e-3f;
        diff_run("vp_lighting", vp_lighting(), gen_default, 24, lo, cl);
    }
    for (unsigned k = 0; k < 5; ++k) {
        char n[32];
        std::snprintf(n, sizeof(n), "fp_alu%u", k);
        RunOpts ao = o;
        ao.rel = k == 2 ? 2e-3f : 2e-4f;
        diff_run(n, fp_alu2(k), gen_default, 24, ao, cb);
    }
    for (unsigned k = 0; k < 5; ++k) {
        char n[32];
        std::snprintf(n, sizeof(n), "int_ops%u", k);
        RunOpts io = o;
        io.exact = true;
        diff_run(n, int_ops(k), gen_int, 64, io);
    }
    {
        RunOpts io = o;
        io.exact = true;
        Module mul;
        mul.stage = Stage::kVertex;
        const auto a = ir::isrc(mul.input(Sem::kGeneric, 0));
        const auto k = immu(mul, 1, 2, 1u << 24, 1u << 31);
        mul.emit(Op::kIMul, ir::odst(mul.output(Sem::kGeneric, 0)), a, k);
        mul.emit(Op::kIMul, ir::odst(mul.output(Sem::kGeneric, 1)), k, a);
        diff_run("imul_pow2", mul, gen_int, 64, io);
    }
    {
        RunOpts io = o;
        io.exact = true;
        g_gsb[0].resize(40), g_gsb[5].resize(100);
        for (unsigned b : {0u, 5u})
            for (uint32_t i = 0; i < g_gsb[b].size(); ++i) g_gsb[b][i] = 0x1000u * b + i + 1;
        diff_run("vp_gfx_sbuf", gfx_sbuf_loads(Stage::kVertex), gen_int, 48, io);
        diff_run("fp_gfx_sbuf", gfx_sbuf_loads(Stage::kFragment), gen_int, 48, io);
        // stores stay compute only
        Module st = gfx_sbuf_loads(Stage::kFragment);
        st.sbufs[0].writes = true;
        const ir::Src z = immu(st, 0, 0, 0, 0);
        st.emit(Op::kStG, ir::Dst{ir::File::kNone, 1, false, 0, 0, ir::kNoRel}, z, z).unit = 0;
        G80Program gp;
        const char* why = nullptr;
        CHECK(ir::validate(st, &why) && !g80_compile(st, o.cg, gp, &why), "fp storage buffer store refused: %s", why ? why : "");
    }
    diff_run("fp_if_renamed", fp_if_renamed(), gen_default, 32, o);
    diff_run("fp_tex_branch", fp_tex_branch(Op::kTex), gen_default, 16, o);
    diff_run("fp_txp_branch", fp_tex_branch(Op::kTxp), gen_default, 16, o);
    diff_run("fp_txb_branch", fp_tex_branch(Op::kTxb), gen_default, 16, o);
    for (unsigned k = 0; k < 5; ++k) {
        char n[32];
        std::snprintf(n, sizeof(n), "fp_flow%u", k);
        diff_run(n, fp_flow(k), gen_default, 64, o);
        RunOpts po = o;
        po.lanes = 0x6; // partially covered quad
        std::snprintf(n, sizeof(n), "fp_flow%u_partial", k);
        diff_run(n, fp_flow(k), gen_default, 16, po);
    }
    {
        std::vector<uint8_t> ca[16];
        float v[64];
        for (unsigned k = 0; k < 64; ++k) v[k] = float(k) * 0.25f;
        ca[0].assign(sizeof(v), 0);
        std::memcpy(ca[0].data(), v, sizeof(v));
        diff_run("vp_arrays", vp_arrays(), gen_arrays, 48, o, ca);
    }
    diff_run("fp_misc", fp_misc(), gen_misc, 24, o);
    {
        RunOpts fo = o;
        fo.cg.flatshade = true;
        diff_run("fp_misc_flatshade", fp_misc(), gen_misc, 8, fo);
        RunOpts bo = o;
        bo.cg.color0_broadcast = true, bo.cg.targets = 4;
        diff_run("fp_color0_broadcast", fp_broadcast(), gen_default, 4, bo);
    }

    struct TexCase {
        TexTarget t;
        Op op;
        uint8_t mask;
    };
    const TexCase tex_cases[] = {
        {TexTarget::k2D, Op::kTex, 0xf},         {TexTarget::k2D, Op::kTxp, 0xb},        {TexTarget::k2D, Op::kTxb, 0xf},
        {TexTarget::k2D, Op::kTxl, 0x6},         {TexTarget::k1D, Op::kTex, 0x9},        {TexTarget::k3D, Op::kTex, 0xf},
        {TexTarget::kRect, Op::kTex, 0x3},       {TexTarget::kCube, Op::kTex, 0xf},      {TexTarget::kCube, Op::kTxl, 0xf},
        {TexTarget::kCube, Op::kTxb, 0x5},       {TexTarget::k1DArray, Op::kTex, 0xf},   {TexTarget::k2DArray, Op::kTxb, 0xf},
        {TexTarget::k2DArray, Op::kTxl, 0x3},    {TexTarget::kShadow1D, Op::kTex, 0xf},  {TexTarget::kShadow2D, Op::kTxp, 0x9},
        {TexTarget::kShadow2D, Op::kTxl, 0x1},   {TexTarget::kShadow2D, Op::kTxb, 0xf},  {TexTarget::kShadowCube, Op::kTex, 0xf},
        {TexTarget::kShadow2DArray, Op::kTex, 0xf}, {TexTarget::k2D, Op::kTxd, 0xf},     {TexTarget::k1DArray, Op::kTxd, 0x3},
        {TexTarget::k3D, Op::kTxd, 0xf},         {TexTarget::kCube, Op::kTxd, 0x7},      {TexTarget::kShadow2D, Op::kTxd, 0x1},
        {TexTarget::k2DArray, Op::kTxd, 0xf},    {TexTarget::k2D, Op::kTxf, 0xf},        {TexTarget::k2DArray, Op::kTxf, 0x5},
        {TexTarget::k3D, Op::kTxf, 0xf},         {TexTarget::k2D, Op::kTxs, 0xf},        {TexTarget::kCube, Op::kTxs, 0x3},
    };
    for (const TexCase& c : tex_cases) {
        char n[48];
        std::snprintf(n, sizeof(n), "tex_t%u_%s_m%x", unsigned(c.t), ir::op_info(c.op).name, c.mask);
        RunOpts to = o;
        to.rel = 1e-3f;
        to.exact = c.op == Op::kTxf || c.op == Op::kTxs;
        const bool groups = c.op == Op::kTxb || c.op == Op::kTxl;
        diff_run(n, fp_tex(c.t, c.op, c.mask, c.op == Op::kTex && c.t == TexTarget::k2D), groups ? gen_tex_groups : gen_tex, 12, to);
    }
    for (uint8_t u = 0; u < 3; ++u) { // 2, 4 and 8 samples (Mesa nv50 NV50LoweringPreSSA::handleTEX isMS)
        RunOpts to = o;
        to.exact = true;
        char n[48];
        std::snprintf(n, sizeof(n), "txf_ms%u", ms_unit(u).n);
        diff_run(n, fp_txf_ms(TexTarget::k2DMS, u, 0xf, true), gen_tex, 12, to);
        std::snprintf(n, sizeof(n), "txf_ms%u_array", ms_unit(u).n);
        diff_run(n, fp_txf_ms(TexTarget::k2DMSArray, uint8_t(u + 3), 0x5, true), gen_tex, 12, to);
    }
    {
        RunOpts to = o;
        to.rel = 1e-3f;
        diff_run("fp_txd_divergent", fp_txd_divergent(), gen_tex, 16, to);
        RunOpts po = to;
        po.lanes = 0x6; // helper lanes take part in the quadon sequence
        diff_run("fp_txd_divergent_partial", fp_txd_divergent(), gen_tex, 8, po);
        diff_run("tex_cube_txd_partial", fp_tex(TexTarget::kCube, Op::kTxd, 0xf), gen_tex, 8, po);
        diff_run("vp_tex_2darray_tex", fp_tex(TexTarget::k2DArray, Op::kTex, 0xf, false, Stage::kVertex), gen_tex, 8, to);
        diff_run("vp_tex_2d_txl", fp_tex(TexTarget::k2D, Op::kTxl, 0xf, false, Stage::kVertex), gen_tex_groups, 8, to);
        RunOpts eo = o;
        eo.exact = true;
        diff_run("fetch_bind_txf", on_unit(fp_tex(TexTarget::k2DArray, Op::kTxf, 0xd), 17), gen_tex, 12, eo);
        diff_run("fetch_bind_txs", on_unit(fp_tex(TexTarget::k3D, Op::kTxs, 0x7), 31), gen_tex, 8, eo);
        diff_run("vp_fetch_bind_txf", on_unit(fp_tex(TexTarget::k2D, Op::kTxf, 0xf, false, Stage::kVertex), 16), gen_tex, 8, eo);
    }
    {
        // In-driver TG4 / LODQ: the lowered module (gather on unit 4, LODQ parameters in binding 7) through the
        // code generator and the simulator against the interpreter
        RunOpts to = o;
        to.rel = 1e-3f;
        const TexTarget gt[] = {TexTarget::k2D, TexTarget::k2DArray, TexTarget::kCube, TexTarget::kRect, TexTarget::kShadow2D,
                                TexTarget::kShadowCube, TexTarget::kShadow2DArray, TexTarget::kShadowRect};
        const TexTarget lt[] = {TexTarget::k1D, TexTarget::k2D, TexTarget::k3D, TexTarget::kCube, TexTarget::k2DArray,
                                TexTarget::kRect, TexTarget::kShadow1DArray};
        uint8_t gu[8] = {};
        gu[3] = 4;
        for (unsigned pass = 0; pass < 2; ++pass)
            for (unsigned i = 0; i < (pass ? std::size(lt) : std::size(gt)); ++i) {
                const TexTarget tt = pass ? lt[i] : gt[i];
                Module src = fp_tex(tt, Op::kTex, 0xf);
                for (auto& in : src.code)
                    if (in.op == Op::kTex) {
                        in.op = pass ? Op::kLodq : Op::kTg4;
                        if (!pass) in.src[1] = ir::msrc(src.imm_u(i & 3, 0, 0, 0));
                    }
                Module low;
                char n[48];
                std::snprintf(n, sizeof(n), "%s_t%u", pass ? "lodq" : "tg4", unsigned(tt));
                CHECK(ir::lower_gather_lodq(src, gu, 7, low), "%s: lowering", n);
                std::vector<std::vector<uint8_t>> cb(low.cbufs.size());
                for (size_t b = 0; b < low.cbufs.size(); ++b) {
                    if (low.cbufs[b].binding != 7) continue;
                    const float p[8] = {float(1 + (i & 1)), 0.25f * float(i % 3), 0.5f, 5.0f, 6.0f, 0, 0, 0};
                    cb[b].resize(low.cbufs[b].vec4s * 16);
                    std::memcpy(cb[b].data() + 3 * ir::kLodqVec4sPerUnit * 16, p, sizeof(p));
                }
                diff_run(n, low, gen_tex, 12, to, cb.data());
            }
        // Seamless cube filtering (seam unit 5): the filtering path while vec4 1 .y is set, else the instruction
        const struct {
            TexTarget t;
            Op op;
        } sc[] = {{TexTarget::kCube, Op::kTex}, {TexTarget::kCube, Op::kTxb}, {TexTarget::kCube, Op::kTxl},
                  {TexTarget::kCube, Op::kTxd}, {TexTarget::kShadowCube, Op::kTex}, {TexTarget::kShadowCube, Op::kTxd}};
        uint8_t su[8] = {};
        su[3] = 5;
        for (const auto& c : sc)
            for (unsigned on = 0; on < 2; ++on) {
                Module low;
                char n[48];
                std::snprintf(n, sizeof(n), "seamless_t%u_%s_%u", unsigned(c.t), ir::op_info(c.op).name, on);
                CHECK(ir::lower_gather_lodq(fp_tex(c.t, c.op, 0xf), gu, 7, low, su), "%s: lowering", n);
                std::vector<std::vector<uint8_t>> cb(low.cbufs.size());
                for (size_t b = 0; b < low.cbufs.size(); ++b) {
                    if (low.cbufs[b].binding != 7) continue;
                    const float p[20] = {2, 0.25f, 0, 5, 3, float(on), 1, 1, 1, 0, 1, 1, 1, 1, 1, 0, 0, 0, 0, 1};
                    cb[b].resize(low.cbufs[b].vec4s * 16);
                    std::memcpy(cb[b].data() + 3 * ir::kLodqVec4sPerUnit * 16, p, sizeof(p));
                }
                diff_run(n, low, gen_tex, 12, to, cb.data());
            }
    }

    std::printf("spilling:\n");
    const uint32_t limits[4] = {63u, 24u, 12u, 8u};
    for (uint32_t g : limits) {
        RunOpts so = o;
        so.cg.max_gprs = g;
        so.cg.max_local_bytes = 0x10000;
        so.rel = 1e-3f;
        char n[32];
        std::snprintf(n, sizeof(n), "vp_pressure_g%u", g);
        diff_run(n, vp_pressure(48), gen_default, 8, so);
        std::snprintf(n, sizeof(n), "fp_flow2_g%u", g);
        diff_run(n, fp_flow(2), gen_default, 16, so);
        std::snprintf(n, sizeof(n), "vp_arrays_g%u", g);
        std::vector<uint8_t> ca[16];
        ca[0].assign(256, 0x3f);
        diff_run(n, vp_arrays(), gen_arrays, 8, so, ca);
        std::snprintf(n, sizeof(n), "int_div_g%u", g);
        RunOpts io = so;
        io.exact = true;
        diff_run(n, int_ops(1), gen_int, 16, io);
        std::snprintf(n, sizeof(n), "tex_pressure_g%u", g);
        diff_run(n, fp_tex_pressure(24), gen_default, 8, so);
        so.cg.max_gprs = g < 16 ? 16 : g; // quadon region values take registers of their own
        std::snprintf(n, sizeof(n), "cube_txd_g%u", so.cg.max_gprs);
        diff_run(n, fp_tex(TexTarget::kCube, Op::kTxd, 0xf), gen_tex, 8, so);
    }

    cs_tests();

    gs_checks();
    line_aa_checks();

    std::printf("random programs:\n");
    random_programs(400);

    std::printf("register allocation invariants:\n");
    ra_checks(vp_transform(), "vp_transform", 63);
    ra_checks(fp_flow(1), "fp_flow1", 63);
    ra_checks(fp_flow(3), "fp_flow3", 63);
    ra_checks(vp_arrays(), "vp_arrays", 63);
    ra_checks(fp_tex(TexTarget::k2DArray, Op::kTxb), "tex_2darray_txb", 63);
    ra_checks(fp_tex(TexTarget::kCube, Op::kTxd), "tex_cube_txd", 63);
    ra_checks(vp_pressure(48), "vp_pressure_g16", 16);
    ra_checks(int_ops(1), "int_div", 63);
    ra_checks(int_ops(1), "int_div_g10", 10);

    std::printf("%d checks, %d failed\n", g_checks, g_fail);
    return g_fail ? 1 : 0;
}
