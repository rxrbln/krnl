// Turing / Ampere / Ada (SM75 / SM80 / SM86 / SM89) code emission: inline control words, 128-bit SASS & SPH v4
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#include "drivers/nv-turing/cg/tur_cg.h"
#include "drivers/nv-turing/cg/sm75.h"
#include "drivers/nv-fermi/cg/lir.h"

namespace fb::tur {
namespace {

using gpu::Vec;
using nvf::Insn;
using nvf::kBadInsn;
using nvf::cg::Kind;
using nvf::cg::LInst;
using nvf::cg::Lir;

struct Item {
    Insn w;
    Kind kind;
    uint32_t target;
    uint64_t rd, wr;
    bool label_before;
};

bool ends_block(Kind k) {
    return k == Kind::kBra || k == Kind::kSync || k == Kind::kBrk || k == Kind::kCont || k == Kind::kExit;
}

unsigned unit(Insn w) { return unsigned(w & 7); }
unsigned opc(Insn w) { return unsigned(w >> 58); }

// Variable-latency producers on SM75/SM80/SM86/SM89 need a write dependency barrier (NAK sm75/sm80_instr_latencies.rs).
bool needs_wr_bar(Insn w) {
    const unsigned u = unit(w), o = opc(w);
    if (u == 0 && (o == 0x30 || o == 0x32 || o == 0x12)) return true; // IPA, MUFU, SHFL/QUADOP
    if (u == 4 && o == 0x0b) return true;                             // S2R
    if (u == 5 && o != 0x38 && o != 0x24 && o != 0x25 && o != 0x32 && o != 0x2e && o != 0x2f) return true; // loads/atomics
    if (u == 6 && (kep::cg::is_tex(w) || o == 0x00 || o == 0x01 || o == 0x05)) return true; // TEX/ISBERD/ALD/LDC
    return false;
}

// Variable-latency consumers (stores / TEX / atomics) need a read barrier so source regs aren't overwritten early.
bool needs_rd_bar(Insn w) {
    const unsigned u = unit(w), o = opc(w);
    if (u == 5 && (o == 0x24 || o == 0x25 || o == 0x32 || o == 0x2e || o == 0x2f || (o >= 0x14 && o <= 0x17)))
        return true;
    if (u == 6 && (kep::cg::is_tex(w) || o == 0x02)) return true; // TEX / AST
    return false;
}

// Fixed-latency execution cycles on Turing/Ampere/Ada (NAK sm75_instr_latencies.rs / sm80_instr_latencies.rs).
unsigned fixed_latency(Insn w, unsigned sm) {
    const unsigned u = unit(w), o = opc(w);
    if (u == 5 && o == 0x38) return 15; // MEMBAR
    if (u == 4 && o == 0x14) return 15; // BAR
    if (u == 2 && o == 0x04) return 5;  // IMAD (from IMUL32I)
    if (u == 3 && o == 0x14) return 5;  // IMAD
    return sm >= 80 ? 4 : 5;
}

bool writes_pred(Insn w) {
    return (unit(w) == 0 && (opc(w) & 0x3c) == 0x08) || (unit(w) == 3 && opc(w) == 0x06) ||
           (unit(w) == 5 && (opc(w) & 0x3b) == 0x2a);
}

bool reads_pred(Insn w) {
    return ((w >> 10) & 7) != 7 || (unit(w) == 4 && opc(w) == 0x08) ||
           (unit(w) == 3 && opc(w) == 0x06 && ((w >> 49) & 7) != 7);
}

uint64_t vreg_mask(const Lir& L, const Vec<uint8_t>& phys, uint32_t v) {
    return ((uint64_t{1} << L.vregs[v].size) - 1) << phys[v];
}

class Emitter {
public:
    Emitter(const Lir& L, const Vec<uint8_t>& phys, unsigned sm) : L_(L), phys_(phys), sm_(sm) {}
    const char* run(Vec<uint32_t>& out, uint32_t& insns);

private:
    const Lir& L_;
    const Vec<uint8_t>& phys_;
    unsigned sm_;
    Vec<Item> it_;
    Vec<uint32_t> lab_;
    bool label_ = false;

    bool put(Insn w, Kind k = Kind::kNormal, uint32_t target = 0, uint64_t rd = 0, uint64_t wr = 0) {
        const bool ok = it_.push({w, k, target, rd, wr, label_});
        label_ = false;
        return ok;
    }
    const char* collect();
    void schedule(Vec<uint32_t>& ctrls) const;
};

const char* Emitter::collect() {
    if (!lab_.resize(L_.labels)) return "out of memory";
    for (uint32_t& l : lab_) l = ~0u;
    for (const LInst& in : L_.code) {
        if (in.kind == Kind::kLabel) {
            lab_[in.target] = static_cast<uint32_t>(it_.size());
            label_ = true;
            continue;
        }
        Insn w = nvf::cg::with_regs(in, phys_);
        if (w == kBadInsn) return "internal: register out of range";
        uint64_t rd = 0, wr = 0;
        nvf::cg::for_uses(L_, in, [&](uint32_t v) { rd |= vreg_mask(L_, phys_, v); });
        nvf::cg::for_defs(in, [&](uint32_t v) { wr |= vreg_mask(L_, phys_, v); });
        if (kep::cg::is_tex(w)) {
            const unsigned tic = unsigned(w >> 32) & 0xff, tsc = unsigned(w >> 40) & 0x1f;
            if (tic != tsc || tic >= kTurMaxTex) return "internal: texture unit without a handle";
            w = kep::cg::tex_handle(w, kTurTexHandles / 4 + tic);
        }
        if (!put(w, in.kind, in.target, rd, wr)) return "out of memory";
    }
    if (label_ && !put(nvf::nop())) return "out of memory";
    return it_.failed() ? "out of memory" : nullptr;
}

// SM75/SM80/SM86/SM89 scoreboard & dependency barrier scheduling (inline 23-bit control word in [127:105]).
void Emitter::schedule(Vec<uint32_t>& ctrls) const {
    uint32_t ready[64] = {}, pready = 0, t = 0;
    uint64_t wr_bar_regs[5] = {};
    uint64_t rd_bar_regs = 0;
    uint8_t next_wr_bar = 0;

    for (size_t i = 0; i < it_.size(); ++i) {
        const Item& x = it_[i];
        uint8_t wt_mask = 0;

        for (uint8_t b = 0; b < 5; ++b) {
            if (wr_bar_regs[b] & (x.rd | x.wr)) {
                wt_mask |= static_cast<uint8_t>(1u << b);
                wr_bar_regs[b] = 0;
            }
        }
        if (rd_bar_regs & x.wr) {
            wt_mask |= static_cast<uint8_t>(1u << 5);
            rd_bar_regs = 0;
        }
        const bool barrier_op = (unit(x.w) == 4 && opc(x.w) == 0x14) || (unit(x.w) == 5 && opc(x.w) == 0x38);
        const bool next_label = i + 1 < it_.size() && it_[i + 1].label_before;
        if (ends_block(x.kind) || barrier_op || x.label_before) {
            for (uint8_t b = 0; b < 5; ++b) {
                if (wr_bar_regs[b]) {
                    wt_mask |= static_cast<uint8_t>(1u << b);
                    wr_bar_regs[b] = 0;
                }
            }
            if (rd_bar_regs) {
                wt_mask |= static_cast<uint8_t>(1u << 5);
                rd_bar_regs = 0;
            }
        }

        uint8_t wr_bar = 7, rd_bar = 7;
        if (needs_wr_bar(x.w) && x.wr) {
            wr_bar = next_wr_bar;
            if (wr_bar_regs[wr_bar]) wt_mask |= static_cast<uint8_t>(1u << wr_bar);
            wr_bar_regs[wr_bar] = x.wr;
            next_wr_bar = static_cast<uint8_t>((next_wr_bar + 1) % 5);
        }
        if (needs_rd_bar(x.w) && x.rd) {
            rd_bar = 5;
            rd_bar_regs |= x.rd;
        }

        const unsigned lat = needs_wr_bar(x.w) ? 1u : fixed_latency(x.w, sm_);
        for (unsigned r = 0; r < 64; ++r)
            if ((x.wr >> r) & 1) ready[r] = t + lat;
        if (writes_pred(x.w)) pready = t + fixed_latency(x.w, sm_);

        uint32_t until = t + 1;
        const bool last = i + 1 == it_.size() || ends_block(x.kind) || next_label;
        for (unsigned r = 0; r < 64; ++r)
            if (last || ((it_[i + 1].rd >> r) & 1)) until = ready[r] > until ? ready[r] : until;
        if ((last || reads_pred(it_[i + 1].w)) && pready > until) until = pready;

        unsigned d = until - t;
        if (x.kind == Kind::kExit && d < 15) d = 15;
        if (barrier_op && d < 15) d = 15;
        if (d < 1) d = 1;
        if (d > 15) d = 15;

        if (next_label && !ends_block(x.kind)) {
            for (uint8_t b = 0; b < 5; ++b)
                if (wr_bar_regs[b] && b != wr_bar) wt_mask |= static_cast<uint8_t>(1u << b), wr_bar_regs[b] = 0;
        }

        const bool no_yield = d < 6 && !wt_mask;
        ctrls.push(cg::ctrl_word(static_cast<uint8_t>(d), no_yield, wr_bar, rd_bar, wt_mask, 0));
        t += d;
    }
}

const char* Emitter::run(Vec<uint32_t>& out, uint32_t& insns) {
    if (const char* e = collect()) return e;
    Vec<uint32_t> ctrls;
    schedule(ctrls);
    const size_t n = it_.size();
    if (ctrls.failed() || !out.reserve(out.size() + n * 4)) return "out of memory";
    // Each SM75+ instruction is 16 bytes (128 bits) with inline control word; byte offset of index k is 16 * k.
    auto addr = [](size_t k) { return static_cast<int32_t>(16 * k); };
    for (size_t k = 0; k < n; ++k) {
        Insn gk = it_[k].w;
        if (nvf::cg::has_target(it_[k].kind)) {
            const int32_t rel = addr(lab_[it_[k].target]) - (addr(k) + 16);
            gk = nvf::cg::with_rel(gk, rel);
        }
        cg::Insn128 w = cg::sm75_encode(gk, sm_);
        if (w == cg::kBadInsn128) return "internal: instruction without an SM75/SM80/SM86/SM89 encoding";
        w = cg::with_ctrl(w, ctrls[k]);
        out.push(static_cast<uint32_t>(w.lo));
        out.push(static_cast<uint32_t>(w.lo >> 32));
        out.push(static_cast<uint32_t>(w.hi));
        out.push(static_cast<uint32_t>(w.hi >> 32));
    }
    insns = static_cast<uint32_t>(n);
    return out.failed() ? "out of memory" : nullptr;
}

} // namespace

bool tur_compile(const gpu::shader::Module& m, unsigned sm, const nvf::Sm20Options& o, nvf::Sm20Program& p,
                 const char** err) {
    p = nvf::Sm20Program{};
    const bool ok_sm = sm == 75 || sm == 80 || sm == 86 || sm == 89;
    nvf::Sm20Options to = o;
    to.sm = static_cast<uint8_t>(sm);
    to.img_global = true;
    Lir L;
    Vec<uint8_t> phys;
    const char* e = ok_sm ? nvf::cg::lower(m, to, L, phys, p) : "unsupported Turing/Ampere/Ada shader model";
    // Upgrade 20-word SPH v3 produced by nvf::cg::lower to 32-word (128-byte) SPH v4 for SM75/SM80/SM86/SM89.
    if (!e && m.stage != gpu::shader::Stage::kCompute) {
        if (p.code.size() == cg::kSphV3Words) {
            p.code[0] = (p.code[0] & ~(0x1fu << 5)) | (4u << 5); // SPH VERSION = 4
            for (unsigned i = cg::kSphV3Words; i < cg::kSphV4Words; ++i)
                if (!p.code.push(0u)) {
                    e = "out of memory";
                    break;
                }
        }
    }
    if (!e) e = Emitter(L, phys, sm).run(p.code, p.insns);
    if (e) p.code.clear();
    if (err) *err = e;
    return !e;
}

} // namespace fb::tur
