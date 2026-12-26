// VideoCore IV QPU instructions: encoding, decoding, restrictions and disassembly
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/bcm-vc4/qpu.h"

namespace fb::vc4::qpu {
namespace {

constexpr uint64_t f(uint64_t v, uint32_t at) { return v << at; }
constexpr uint32_t g(uint64_t w, uint32_t at, uint32_t bits) { return static_cast<uint32_t>(w >> at) & ((1u << bits) - 1u); }

bool op_ok(AddOp o) {
    const uint32_t v = static_cast<uint32_t>(o);
    return v <= 8 || (v >= 12 && v <= 24) || v == 30 || v == 31;
}
bool alu(const Instr& i) { return i.sig != Sig::kLoadImm && i.sig != Sig::kBranch; }

} // namespace

bool encode(const Instr& i, uint64_t& w) {
    if (i.waddr_add > 63 || i.waddr_mul > 63) return false;
    w = f(static_cast<uint64_t>(i.sig), 60) | f(i.ws, 44) | f(i.waddr_add, 38) | f(i.waddr_mul, 32);
    if (i.sig == Sig::kBranch) {
        const uint32_t c = static_cast<uint32_t>(i.br);
        if (i.br_raddr_a > 31 || (c > 11 && c != 15)) return false;
        w |= f(c, 52) | f(i.br_rel, 51) | f(i.br_reg, 50) | f(i.br_raddr_a, 45) | i.imm;
        return true;
    }
    w |= f(i.pm, 56) | f(static_cast<uint64_t>(i.pack), 52) | f(static_cast<uint64_t>(i.cond_add), 49) |
         f(static_cast<uint64_t>(i.cond_mul), 46) | f(i.sf, 45);
    if (i.pm && i.pack != Pack::kNone && (i.pack < Pack::k8888 || i.pack > Pack::k8d)) return false;
    if (i.sig == Sig::kLoadImm) {
        if (i.unpack != Unpack::kNone) return false; // per-element modes are not used
        w |= i.imm;
        return true;
    }
    if (!op_ok(i.op_add) || i.raddr_a > 63 || i.raddr_b > 63) return false;
    if ((i.add_a | i.add_b | i.mul_a | i.mul_b) > 7) return false;
    w |= f(static_cast<uint64_t>(i.unpack), 57) | f(static_cast<uint64_t>(i.op_mul), 29) | f(static_cast<uint64_t>(i.op_add), 24) |
         f(i.raddr_a, 18) | f(i.raddr_b, 12) | f(i.add_a, 9) | f(i.add_b, 6) | f(i.mul_a, 3) | f(i.mul_b, 0);
    return true;
}

bool decode(uint64_t w, Instr& i) {
    i = Instr{};
    i.sig = static_cast<Sig>(g(w, 60, 4));
    i.ws = g(w, 44, 1), i.waddr_add = static_cast<uint8_t>(g(w, 38, 6)), i.waddr_mul = static_cast<uint8_t>(g(w, 32, 6));
    if (i.sig == Sig::kBranch) {
        const uint32_t c = g(w, 52, 4);
        i.br = static_cast<BrCond>(c), i.br_rel = g(w, 51, 1), i.br_reg = g(w, 50, 1);
        i.br_raddr_a = static_cast<uint8_t>(g(w, 45, 5)), i.imm = static_cast<uint32_t>(w);
        return c <= 11 || c == 15;
    }
    i.pm = g(w, 56, 1), i.pack = static_cast<Pack>(g(w, 52, 4));
    i.cond_add = static_cast<Cond>(g(w, 49, 3)), i.cond_mul = static_cast<Cond>(g(w, 46, 3)), i.sf = g(w, 45, 1);
    const bool pack_ok = !i.pm || i.pack == Pack::kNone || (i.pack >= Pack::k8888 && i.pack <= Pack::k8d);
    if (i.sig == Sig::kLoadImm) {
        i.imm = static_cast<uint32_t>(w);
        return pack_ok && !g(w, 57, 3);
    }
    i.unpack = static_cast<Unpack>(g(w, 57, 3));
    i.op_mul = static_cast<MulOp>(g(w, 29, 3)), i.op_add = static_cast<AddOp>(g(w, 24, 5));
    i.raddr_a = static_cast<uint8_t>(g(w, 18, 6)), i.raddr_b = static_cast<uint8_t>(g(w, 12, 6));
    i.add_a = static_cast<uint8_t>(g(w, 9, 3)), i.add_b = static_cast<uint8_t>(g(w, 6, 3));
    i.mul_a = static_cast<uint8_t>(g(w, 3, 3)), i.mul_b = static_cast<uint8_t>(g(w, 0, 3));
    return pack_ok && op_ok(i.op_add);
}

bool small_imm(uint32_t v, uint8_t& index) {
    if (v < 16 || v >= 0xfffffff0u) return index = static_cast<uint8_t>(v & 31u), true;
    if (v & 0x7fffffu) return false;
    const uint32_t e = v >> 23; // 1.0 is 127
    if (e >= 127 && e <= 134) return index = static_cast<uint8_t>(32 + e - 127), true;
    if (e >= 119 && e <= 126) return index = static_cast<uint8_t>(40 + e - 119), true;
    return false;
}

uint32_t small_imm_value(uint8_t index) {
    if (index < 16) return index;
    if (index < 32) return index - 32u;
    if (index < 40) return (127u + index - 32u) << 23;
    if (index < 48) return (119u + index - 40u) << 23;
    return 0;
}

bool reads_mux(const Instr& i, uint8_t mux) {
    if (!alu(i)) return false;
    return (i.op_add != AddOp::kNop && (i.add_a == mux || i.add_b == mux)) || (i.op_mul != MulOp::kNop && (i.mul_a == mux || i.mul_b == mux));
}
bool reads_a(const Instr& i, uint8_t raddr) {
    if (i.sig == Sig::kBranch) return i.br_reg && i.br_raddr_a == raddr;
    return alu(i) && i.raddr_a == raddr && (raddr >= 32 || reads_mux(i, kMuxA)); // peripheral reads happen without a mux
}
bool reads_b(const Instr& i, uint8_t raddr) {
    return alu(i) && i.sig != Sig::kSmallImm && i.raddr_b == raddr && (raddr >= 32 || reads_mux(i, kMuxB));
}

uint32_t peripherals(const Instr& i) {
    uint32_t n = 0;
    n += is_sfu(i.waddr_add) || is_tmu(i.waddr_add) || is_tlb(i.waddr_add);
    n += is_sfu(i.waddr_mul) || is_tmu(i.waddr_mul) || is_tlb(i.waddr_mul);
    n += reads_a(i, rd::kMutex) + reads_b(i, rd::kMutex);
    switch (i.sig) {
    case Sig::kCovLoad: case Sig::kColorLoad: case Sig::kColorLoadEnd: case Sig::kLdtmu0: case Sig::kLdtmu1: case Sig::kAlphaLoad: ++n; break;
    default: break;
    }
    return n;
}

bool touches_tlb(const Instr& i) {
    return is_tlb(i.waddr_add) || is_tlb(i.waddr_mul) || i.sig == Sig::kColorLoad || i.sig == Sig::kColorLoadEnd ||
           i.sig == Sig::kCovLoad || i.sig == Sig::kAlphaLoad || i.sig == Sig::kWaitSb;
}

uint32_t uniforms(const Instr& i, uint32_t (&params)[2]) {
    uint32_t n = reads_uniform(i);
    const uint8_t dst[2] = {i.waddr_add, i.waddr_mul};
    for (uint8_t w : dst) {
        if (!is_tmu(w)) continue;
        uint32_t& p = params[w >= wr::kTmu1S];
        const bool s = w == wr::kTmu0S || w == wr::kTmu1S;
        n += !s || p;
        p = s ? 0 : p + 1;
    }
    return n;
}

bool validate(const uint64_t* code, uint32_t n, bool fragment, bool threaded, const char** why, uint32_t* at) {
    auto bad = [&](uint32_t i, const char* w) {
        if (why) *why = w;
        if (at) *at = i;
        return false;
    };
    constexpr int32_t kFar = -100;
    int32_t sfu = kFar, tlb_z = kFar, unif_addr = kFar, vr_setup = kFar, thrsw = kFar, end = -1, noswap = kFar, branch = kFar;
    bool locked = false, last_thrsw = false;
    uint32_t params[2] = {};
    uint32_t fetched = 0, queued = 0; // TMU results of the lookups before the last switch, and lookups since
    Instr p; // the previous instruction
    for (uint32_t k = 0; k < n; ++k) {
        const int32_t t = static_cast<int32_t>(k);
        Instr i;
        if (!decode(code[k], i)) return bad(k, "not an instruction");
        const uint8_t wa = i.ws ? i.waddr_mul : i.waddr_add, wb = i.ws ? i.waddr_add : i.waddr_mul;
        if (peripherals(i) > 1) return bad(k, "two peripheral accesses");
        const uint32_t unifs = uniforms(i, params);
        if (unifs > 1) return bad(k, "two uniforms");
        if (params[0] > 3 || params[1] > 3) return bad(k, "too many TMU coordinates");
        if (i.waddr_add == i.waddr_mul && i.waddr_add >= 32 && i.waddr_add != wr::kNop && !(i.sig == Sig::kLoadImm))
            return bad(k, "both units write one register");
        const uint8_t pa = p.ws ? p.waddr_mul : p.waddr_add, pb = p.ws ? p.waddr_add : p.waddr_mul;
        if (k && ((pa < 32 && reads_a(i, pa)) || (pb < 32 && reads_b(i, pb)))) return bad(k, "register read right after its write");
        const bool r4_written = is_sfu(i.waddr_add) || is_sfu(i.waddr_mul) || i.sig == Sig::kLdtmu0 || i.sig == Sig::kLdtmu1 ||
                                i.sig == Sig::kColorLoad || i.sig == Sig::kCovLoad || i.sig == Sig::kAlphaLoad;
        if (t - sfu <= 2 && (r4_written || reads_mux(i, kR4))) return bad(k, "r4 used too early after an SFU write");
        if (is_sfu(i.waddr_add) || is_sfu(i.waddr_mul)) sfu = t;
        if (i.sig == Sig::kSmallImm && i.raddr_b >= 48) {
            if (i.op_mul != MulOp::kNop && (i.mul_a > kR3 || i.mul_b > kR3)) return bad(k, "rotation of no accumulator");
            const uint8_t before[2] = {p.waddr_add, p.waddr_mul};
            for (uint8_t w : before)
                if (k && ((i.raddr_b == 48 && w == wr::kR5) || w == wr::kR0 + i.mul_a || w == wr::kR0 + i.mul_b))
                    return bad(k, "rotation right after the write of its input");
        }
        if (t - tlb_z <= 2 && reads_a(i, rd::kMsRev)) return bad(k, "sample mask read too early after a Z write");
        if (wa == wr::kTlbZ || wb == wr::kTlbZ) tlb_z = t;
        if (unifs && t - unif_addr <= 2) return bad(k, "uniform too early after its address");
        if (wa == wr::kUnifAddr || wb == wr::kUnifAddr) unif_addr = t;
        if ((is_tmu(wa) || is_tmu(wb)) && t - noswap <= 3) return bad(k, "TMU write too early after TMU_NOSWAP");
        if (wa == wr::kTmuNoswap || wb == wr::kTmuNoswap) noswap = t;
        if ((reads_a(i, rd::kVpm) || reads_b(i, rd::kVpm)) && t - vr_setup <= 3) return bad(k, "VPM read too early after its setup");
        if (wa == wr::kVpmSetup) vr_setup = t;
        if (fragment && t < 2 && touches_tlb(i)) return bad(k, "scoreboard wait in the first two instructions");
        if (touches_tlb(i)) {
            if (threaded && !last_thrsw) return bad(k, "tile buffer access before the last thread switch");
            if (threaded && t < thrsw + 3) return bad(k, "tile buffer access in the slots of a thread switch");
            locked = true;
        }
        if (i.sig == Sig::kThrsw || i.sig == Sig::kLastThrsw) {
            if (!threaded) return bad(k, "thread switch of a single thread");
            if (locked || last_thrsw) return bad(k, "thread switch after the last one or with the scoreboard");
            if (t < thrsw + 3 || t < branch + 4) return bad(k, "thread switch in the slots of another or of a branch");
            thrsw = t, last_thrsw = i.sig == Sig::kLastThrsw;
        }
        if (threaded && t == thrsw + 3) {
            if (fetched) return bad(k, "thread switch with unread TMU results");
            fetched = queued, queued = 0;
        }
        if (i.sig == Sig::kLdtmu0 || i.sig == Sig::kLdtmu1) {
            uint32_t& q = threaded ? fetched : queued;
            if (!q) return bad(k, "TMU result without a lookup");
            --q;
        }
        const uint8_t written[2] = {wa, wb};
        for (uint8_t w : written) queued += w == wr::kTmu0S || w == wr::kTmu1S;
        if (i.sig == Sig::kBranch) {
            if (t < branch + 4 || t < thrsw + 3) return bad(k, "branch in the slots of another or of a thread switch");
            branch = t;
        }
        if (i.sig == Sig::kEnd || i.sig == Sig::kColorLoadEnd) {
            if (end >= 0) return bad(k, "second program end");
            if (wa < 32 || wb < 32) return bad(k, "register write in the program end");
            if (touches_tlb(i) && !locked) return bad(k, "scoreboard wait in the program end");
            if (t < branch + 4 || t < thrsw + 3) return bad(k, "program end in the slots of a branch or thread switch");
            end = t;
        }
        if (end >= 0) {
            if (t > end + 2) return bad(k, "code after the program end");
            constexpr uint8_t kFifos[] = {rd::kUnif, rd::kVary, rd::kVpm};
            for (uint8_t r : kFifos)
                if (reads_a(i, r) || reads_b(i, r)) return bad(k, "peripheral read at the program end");
            for (uint8_t w : written) {
                if (is_tmu(w) || (w >= wr::kVpm && w <= wr::kVpmAddr)) return bad(k, "peripheral write at the program end");
                if (w == 14) return bad(k, "register 14 at the program end");
                if (w == wr::kTlbZ && t == end + 2) return bad(k, "Z write in the last instruction");
            }
            if (reads_a(i, 14) || reads_b(i, 14)) return bad(k, "register 14 at the program end");
        }
        p = i;
    }
    if (end < 0 || static_cast<uint32_t>(end) + 3 != n) return bad(n, "no program end");
    if (threaded && !last_thrsw) return bad(n, "no last thread switch");
    if (fetched || queued) return bad(n, "TMU results left");
    return true;
}

namespace {

struct Text {
    char* p;
    size_t cap, n = 0;
    void c(char ch) {
        if (n + 1 < cap) p[n] = ch;
        ++n;
    }
    void s(const char* t) {
        while (*t) c(*t++);
    }
    void u(uint32_t v) {
        if (v >= 10) u(v / 10);
        c(static_cast<char>('0' + v % 10));
    }
    void x(uint32_t v) {
        s("0x");
        for (int k = 28; k >= 0; k -= 4) c("0123456789abcdef"[v >> k & 15]);
    }
};

const char* const kSigs[16] = {"bkpt", "", "thrsw", "end", "sbwait", "sbdone", "lthrsw", "loadcv", "loadc", "ldcend", "ldtmu0", "ldtmu1", "loadam", "", "", ""};
const char* const kAdds[32] = {"nop", "fadd", "fsub", "fmin", "fmax", "fminabs", "fmaxabs", "ftoi", "itof", "?", "?", "?", "add", "sub", "shr", "asr",
                               "ror", "shl", "min", "max", "and", "or", "xor", "not", "clz", "?", "?", "?", "?", "?", "v8adds", "v8subs"};
const char* const kMuls[8] = {"nop", "fmul", "mul24", "v8muld", "v8min", "v8max", "v8adds", "v8subs"};
const char* const kConds[8] = {".never", "", ".zs", ".zc", ".ns", ".nc", ".cs", ".cc"};
const char* const kBrs[16] = {".allzs", ".allzc", ".anyzs", ".anyzc", ".allns", ".allnc", ".anyns", ".anync", ".allcs", ".allcc", ".anycs", ".anycc", "?", "?", "?", ""};
const char* const kPacks[16] = {"", ".16a", ".16b", ".8888", ".8a", ".8b", ".8c", ".8d", ".sat", ".16as", ".16bs", ".8888s", ".8as", ".8bs", ".8cs", ".8ds"};
const char* const kUnpacks[8] = {"", ".16a", ".16b", ".8dr", ".8a", ".8b", ".8c", ".8d"};
const char* const kWr[32] = {"r0", "r1", "r2", "r3", "tmu_noswap", "r5", "host_int", "-", "unif_addr", "quad", "ms_rev", "stencil", "tlb_z", "tlb_c_ms", "tlb_c",
                             "tlb_alpha", "vpm", "vpm_setup", "vpm_addr", "mutex", "recip", "rsqrt", "exp", "log", "t0s", "t0t", "t0r", "t0b", "t1s", "t1t", "t1r", "t1b"};

const char* rd_name(uint8_t r, bool b) {
    switch (r) {
    case rd::kUnif: return "unif";
    case rd::kVary: return "vary";
    case rd::kElemQpu: return b ? "qpu" : "elem";
    case rd::kNop: return "-";
    case rd::kXy: return b ? "y" : "x";
    case rd::kMsRev: return b ? "rev" : "ms";
    case rd::kVpm: return "vpm";
    case rd::kVpmBusy: return "vpm_busy";
    case rd::kVpmWait: return "vpm_wait";
    case rd::kMutex: return "mutex";
    default: return nullptr;
    }
}

void dst(Text& t, uint8_t w, bool file_b) {
    if (w < 32) t.s(file_b ? "rb" : "ra"), t.u(w);
    else t.s(kWr[w - 32]);
}

void src(Text& t, const Instr& i, uint8_t mux) {
    if (mux < kMuxA) {
        t.c('r'), t.u(mux);
        if (mux == kR4 && i.pm) t.s(kUnpacks[static_cast<uint32_t>(i.unpack)]);
        return;
    }
    if (mux == kMuxB && i.sig == Sig::kSmallImm) {
        const uint32_t v = small_imm_value(i.raddr_b);
        if (i.raddr_b < 16) t.u(v);
        else if (i.raddr_b < 32) t.c('-'), t.u(0u - v);
        else if (i.raddr_b < 40) t.u(1u << (i.raddr_b - 32)), t.s(".0");
        else if (i.raddr_b < 48) t.s("1/"), t.u(1u << (48 - i.raddr_b));
        else t.s("rot"), t.u(i.raddr_b - 48u);
        return;
    }
    const uint8_t r = mux == kMuxA ? i.raddr_a : i.raddr_b;
    if (r < 32) t.s(mux == kMuxA ? "ra" : "rb"), t.u(r);
    else if (const char* nm = rd_name(r, mux == kMuxB)) t.s(nm);
    else t.s("?");
    if (mux == kMuxA && !i.pm) t.s(kUnpacks[static_cast<uint32_t>(i.unpack)]);
}

} // namespace

size_t disasm(uint64_t w, char* out, size_t cap) {
    Text t{out, cap};
    Instr i;
    if (!decode(w, i)) {
        t.s("invalid");
    } else if (i.sig == Sig::kBranch) {
        t.s("br"), t.s(kBrs[static_cast<uint32_t>(i.br)]), t.c(' ');
        if (i.br_reg) t.s("ra"), t.u(i.br_raddr_a), t.s(" + ");
        t.x(i.imm);
        if (i.br_rel) t.s(" rel");
    } else {
        const bool ldi = i.sig == Sig::kLoadImm;
        if (ldi) t.s("ldi "), t.x(i.imm), t.s(" -> ");
        for (int u = 0; u < 2; ++u) {
            const uint8_t wa = u ? i.waddr_mul : i.waddr_add;
            const Cond c = u ? i.cond_mul : i.cond_add;
            const uint32_t op = u ? static_cast<uint32_t>(i.op_mul) : static_cast<uint32_t>(i.op_add);
            const bool file_b = u != (i.ws ? 1 : 0);
            if (u) t.s(" ; ");
            if (!ldi && !op) {
                t.s("nop");
                continue;
            }
            if (!ldi) t.s(u ? kMuls[op] : kAdds[op]);
            t.s(kConds[static_cast<uint32_t>(c)]);
            if (i.sf && (u ? i.op_add == AddOp::kNop || i.cond_add == Cond::kNever : c != Cond::kNever)) t.s(".sf");
            t.c(' '), dst(t, wa, file_b);
            if (i.pm ? u == 1 : !file_b) t.s(kPacks[static_cast<uint32_t>(i.pack)]);
            if (ldi) continue;
            t.s(", "), src(t, i, u ? i.mul_a : i.add_a), t.s(", "), src(t, i, u ? i.mul_b : i.add_b);
        }
        if (*kSigs[static_cast<uint32_t>(i.sig)]) t.s(" ; "), t.s(kSigs[static_cast<uint32_t>(i.sig)]);
    }
    if (cap) out[t.n < cap ? t.n : cap - 1] = 0;
    return t.n;
}

} // namespace fb::vc4::qpu
