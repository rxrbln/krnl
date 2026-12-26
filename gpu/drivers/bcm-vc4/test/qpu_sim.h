// VideoCore IV QPU simulator for host tests: one batch of 16 elements, with the pipeline latencies a program may see
// Copyright (C) 2026 René Rebe <rene@exactco.de>
// SPDX-License-Identifier: GPL-2.0-only

#pragma once

#include "drivers/bcm-vc4/qpu.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <string>
#include <vector>

namespace vc4sim {

namespace qpu = fb::vc4::qpu;
namespace rd = fb::vc4::qpu::rd;
namespace wr = fb::vc4::qpu::wr;
using qpu::AddOp;
using qpu::Cond;
using qpu::MulOp;
using qpu::Pack;
using qpu::Sig;
using qpu::Unpack;

constexpr int kLanes = 16;
using L16 = std::array<uint32_t, kLanes>;
constexpr uint32_t kPoison = 0x7fa5a5a5u, kStreamBase = 0x4a000000u;

inline float f(uint32_t v) { return __builtin_bit_cast(float, v); }
inline uint32_t u(float v) { return __builtin_bit_cast(uint32_t, v); }
inline float flush(float v) { return std::fpclassify(v) == FP_SUBNORMAL ? std::copysign(0.0f, v) : v; }

inline float from_half(uint16_t h) {
    const int e = h >> 10 & 31, m = h & 1023;
    const float s = h & 0x8000 ? -1.0f : 1.0f;
    if (e == 31) return m ? NAN : s * INFINITY;
    return s * (e ? std::ldexp(1.0f + float(m) / 1024.0f, e - 15) : std::ldexp(float(m), -24));
}

// Coordinates and configuration words of one lookup in the order written; direct: a memory address in S alone
struct Lookup {
    std::vector<std::pair<uint8_t, L16>> coord; // register, value
    std::vector<uint32_t> config;
    bool direct = false;
    const L16* reg(uint8_t w) const {
        for (auto& c : coord)
            if (c.first == w) return &c.second;
        return nullptr;
    }
};

struct Sim {
    // Inputs
    std::vector<uint64_t> code;
    std::vector<uint32_t> uniforms;
    bool fs = false, threaded = false;
    std::vector<std::pair<L16, L16>> varyings; // partial, C
    std::vector<L16> vpm_in;
    L16 x{}, y{}, ms{}, rev{}, dest{};
    L16 zpass{};                                // lanes that pass depth and stencil
    std::function<void(Sim&)> on_z;             // sets zpass from z_value and z_mask, if given
    uint32_t stream_base = kStreamBase;         // address of the uniforms
    std::function<L16(const Lookup&)> tmu;
    uint64_t limit = 1u << 26;
    // State
    L16 ra[32], rb[32], acc[6];
    bool z[kLanes] = {}, n[kLanes] = {};
    // Results
    std::vector<uint32_t> stencil;
    bool z_written = false, color_written = false, unlocked = false;
    L16 z_value{}, z_mask{}, color{}, color_mask{};
    std::vector<L16> vpm_out;
    uint64_t executed = 0;
    std::string error;

    bool err(const std::string& e) {
        if (error.empty()) error = "at " + std::to_string(pc_) + ": " + e;
        return false;
    }

    bool run() {
        for (auto& r : ra) {
            if (&r != &ra[15] || !fs) r.fill(kPoison);
        }
        for (auto& r : rb)
            if (&r != &rb[15] || !fs) r.fill(kPoison);
        for (auto& r : acc) r.fill(kPoison);
        for (int i = 0; i < 32; ++i) wa_[i] = wb_[i] = -9;
        pc_ = 0;
        int64_t end = -1, branch_at = -1, switch_at = -1;
        uint32_t target = 0;
        for (t_ = 0;; ++t_) {
            if (end >= 0 && t_ == end + 3) break;
            if (pc_ >= code.size()) return err("ran off the program");
            if (executed++ > limit) return err("instruction limit");
            qpu::Instr in;
            if (!qpu::decode(code[pc_], in)) return err("bad instruction");
            if (r4_at_ == t_) acc[4] = r4_, r4_at_ = -1;
            if (!step(in)) return false;
            if (in.sig == Sig::kEnd) end = t_;
            if (in.sig == Sig::kThrsw || in.sig == Sig::kLastThrsw) switch_at = t_;
            if (in.sig == Sig::kUnlockSb) unlocked = true;
            if (switch_at >= 0 && t_ == switch_at + 2) {
                for (auto& r : acc) r.fill(kPoison);
                if (r4_at_ >= 0) return err("SFU result across a thread switch");
                flags_ok_ = false;
                while (!requests_.empty()) ready_.push_back(requests_.front()), requests_.pop_front();
                switch_at = -1;
            }
            uint32_t next = pc_ + 1;
            if (branch_at >= 0 && t_ == branch_at + 3) next = target, branch_at = -1;
            if (in.sig == Sig::kBranch) {
                bool take;
                if (!branch_taken(in, take)) return false;
                if (take) branch_at = t_, target = uint32_t(int32_t(pc_ + 4) + int32_t(in.imm) / 8);
            }
            pc_ = next;
        }
        if (vary_ != varyings.size()) return err("varyings left");
        if (!requests_.empty() || !ready_.empty() || !lookup_.coord.empty()) return err("lookups left");
        if (!reads_.empty() || vpm_read_ != vpm_in.size()) return err("VPM words left: read " + std::to_string(vpm_read_));
        return true;
    }

  private:
    uint32_t pc_ = 0;
    int64_t t_ = 0, r4_at_ = -1, unif_at_ = -9;
    int64_t wa_[32], wb_[32];
    L16 r4_{};
    uint32_t unif_ = 0;
    size_t vary_ = 0, vpm_read_ = 0;
    bool flags_ok_ = false, write_setup_ = false;
    Lookup lookup_;
    std::deque<Lookup> requests_, ready_;
    struct Setup { uint32_t row, left; int64_t at; };
    std::deque<Setup> reads_;

    bool take_uniform(uint32_t& v) {
        if (t_ - unif_at_ <= 2) return err("uniform too early after its address");
        if (unif_ >= uniforms.size()) return err("uniform stream overrun");
        v = uniforms[unif_++];
        return true;
    }
    bool branch_taken(const qpu::Instr& in, bool& take) {
        take = true;
        if (in.br == qpu::BrCond::kAlways) return true;
        if (!flags_ok_) return err("branch on undefined flags");
        int zs = 0, ns = 0;
        for (int l = 0; l < kLanes; ++l) zs += z[l], ns += n[l];
        using B = qpu::BrCond;
        switch (in.br) {
        case B::kAllZs: take = zs == kLanes; break;
        case B::kAllZc: take = zs == 0; break;
        case B::kAnyZs: take = zs > 0; break;
        case B::kAnyZc: take = zs < kLanes; break;
        case B::kAllNs: take = ns == kLanes; break;
        case B::kAllNc: take = ns == 0; break;
        case B::kAnyNs: take = ns > 0; break;
        case B::kAnyNc: take = ns < kLanes; break;
        default: return err("branch on C");
        }
        return true;
    }
    bool cond(Cond c, int l) const {
        switch (c) {
        case Cond::kNever: return false;
        case Cond::kAlways: return true;
        case Cond::kZs: return z[l];
        case Cond::kZc: return !z[l];
        case Cond::kNs: return n[l];
        case Cond::kNc: return !n[l];
        default: return false;
        }
    }

    // Peripheral or file read of one port
    bool port(uint8_t r, bool b, L16& v) {
        if (r < 32) {
            if (t_ - (b ? wb_ : wa_)[r] == 1) return err("register read right after its write");
            v = (b ? rb : ra)[r];
            return true;
        }
        switch (r) {
        case rd::kUnif: {
            uint32_t w;
            if (!take_uniform(w)) return false;
            v.fill(w);
            return true;
        }
        case rd::kVary:
            if (vary_ >= varyings.size()) return err("no varying left");
            v = varyings[vary_].first, r5_ = varyings[vary_].second, r5_new_ = true;
            ++vary_;
            return true;
        case rd::kElemQpu:
            for (int l = 0; l < kLanes; ++l) v[l] = b ? 0 : uint32_t(l);
            return true;
        case rd::kXy: v = b ? y : x; return true;
        case rd::kMsRev: v = b ? rev : ms; return true;
        case rd::kVpm:
            if (reads_.empty()) return err("VPM read without a setup");
            if (t_ - reads_.front().at <= 3) return err("VPM read too early");
            if (reads_.front().row >= vpm_in.size()) return err("VPM row out of range");
            v = vpm_in[reads_.front().row++], ++vpm_read_;
            if (!--reads_.front().left) reads_.pop_front();
            return true;
        case rd::kNop: v.fill(kPoison); return true;
        default: return err("read of register " + std::to_string(r));
        }
    }

    static uint32_t unpack(uint32_t v, Unpack p, bool as_float) {
        const uint32_t k = uint32_t(p);
        if (p == Unpack::kNone) return v;
        if (p == Unpack::k8dRep) return (v >> 24) * 0x01010101u;
        if (p == Unpack::k16a || p == Unpack::k16b) {
            const uint16_t h = uint16_t(p == Unpack::k16b ? v >> 16 : v);
            return as_float ? u(from_half(h)) : uint32_t(int32_t(int16_t(h)));
        }
        const uint32_t b = v >> (8 * (k - uint32_t(Unpack::k8a))) & 0xff;
        return as_float ? u(float(b) / 255.0f) : b;
    }

    static bool add_float(AddOp o) { return o >= AddOp::kFadd && o <= AddOp::kFtoi; }
    static uint32_t bytes(uint32_t a, uint32_t b, uint32_t (*op)(uint32_t, uint32_t)) {
        uint32_t r = 0;
        for (int k = 0; k < 32; k += 8) r |= (op(a >> k & 255, b >> k & 255) & 255) << k;
        return r;
    }
    static uint32_t adds(uint32_t a, uint32_t b) { return a + b > 255 ? 255 : a + b; }
    static uint32_t subs(uint32_t a, uint32_t b) { return a > b ? a - b : 0; }

    static uint32_t add_alu(AddOp o, uint32_t a, uint32_t b) {
        const float x = flush(f(a)), y = flush(f(b));
        switch (o) {
        case AddOp::kFadd: return u(flush(x + y));
        case AddOp::kFsub: return u(flush(x - y));
        case AddOp::kFmin: return u(std::fmin(x, y));
        case AddOp::kFmax: return u(std::fmax(x, y));
        case AddOp::kFminabs: return u(std::fmin(std::fabs(x), std::fabs(y)));
        case AddOp::kFmaxabs: return u(std::fmax(std::fabs(x), std::fabs(y)));
        case AddOp::kFtoi: return std::fabs(x) < 2147483648.0f ? uint32_t(int32_t(x)) : 0x5bad5badu; // not documented
        case AddOp::kItof: return u(float(int32_t(a)));
        case AddOp::kAdd: return a + b;
        case AddOp::kSub: return a - b;
        case AddOp::kShr: return a >> (b & 31);
        case AddOp::kAsr: return uint32_t(int32_t(a) >> (b & 31));
        case AddOp::kRor: return b & 31 ? a >> (b & 31) | a << (32 - (b & 31)) : a;
        case AddOp::kShl: return a << (b & 31);
        case AddOp::kMin: return int32_t(a) < int32_t(b) ? a : b;
        case AddOp::kMax: return int32_t(a) > int32_t(b) ? a : b;
        case AddOp::kAnd: return a & b;
        case AddOp::kOr: return a | b;
        case AddOp::kXor: return a ^ b;
        case AddOp::kNot: return ~a;
        case AddOp::kClz: return a ? uint32_t(__builtin_clz(a)) : 32;
        case AddOp::kV8adds: return bytes(a, b, adds);
        case AddOp::kV8subs: return bytes(a, b, subs);
        default: return kPoison;
        }
    }
    static uint32_t mul_alu(MulOp o, uint32_t a, uint32_t b) {
        switch (o) {
        case MulOp::kFmul: return u(flush(flush(f(a)) * flush(f(b))));
        case MulOp::kMul24: return (a & 0xffffff) * (b & 0xffffff);
        case MulOp::kV8muld: return bytes(a, b, [](uint32_t p, uint32_t q) { return (p * q + 127) / 255; });
        case MulOp::kV8min: return bytes(a, b, [](uint32_t p, uint32_t q) { return p < q ? p : q; });
        case MulOp::kV8max: return bytes(a, b, [](uint32_t p, uint32_t q) { return p > q ? p : q; });
        case MulOp::kV8adds: return bytes(a, b, adds);
        case MulOp::kV8subs: return bytes(a, b, subs);
        default: return kPoison;
        }
    }
    // About ten bits, deliberately off by a part of them
    static float table(float v, uint32_t in) {
        if (!std::isfinite(v) || v == 0.0f) return v;
        return v * (1.0f + (in & 1 ? 1.0f : -1.0f) / 1800.0f);
    }

    bool step(const qpu::Instr& in) {
        r5_new_ = false;
        if (in.sig == Sig::kBranch) return true;
        const bool ldi = in.sig == Sig::kLoadImm, simm = in.sig == Sig::kSmallImm;
        L16 pa, pb;
        pa.fill(kPoison), pb.fill(kPoison);
        if (!ldi) {
            if ((in.raddr_a >= 32 || qpu::reads_mux(in, qpu::kMuxA)) && !port(in.raddr_a, false, pa)) return false;
            if (simm) pb.fill(qpu::small_imm_value(in.raddr_b));
            // both ports on one FIFO see one word
            else if (in.raddr_b >= 32 && in.raddr_b != rd::kNop && in.raddr_b == in.raddr_a && in.raddr_b != rd::kXy && in.raddr_b != rd::kMsRev) return err("FIFO on both ports");
            else if ((in.raddr_b >= 32 || qpu::reads_mux(in, qpu::kMuxB)) && !port(in.raddr_b, true, pb)) return false;
        }
        auto val = [&](uint8_t mux, bool fl, int l) {
            if (mux == qpu::kMuxA) return in.pm ? pa[l] : unpack(pa[l], in.unpack, fl);
            if (mux == qpu::kMuxB) return pb[l];
            if (mux == qpu::kR4 && in.pm) return unpack(acc[4][l], in.unpack, true);
            return acc[mux][l];
        };
        if (!ldi && qpu::reads_mux(in, qpu::kR4) && r4_at_ >= 0) return err("r4 read before the SFU is done");
        L16 res[2];
        const uint32_t rot = simm && in.raddr_b > 48 ? in.raddr_b - 48u : 0;
        for (int l = 0; l < kLanes; ++l) {
            if (ldi) {
                res[0][l] = res[1][l] = in.imm;
                continue;
            }
            const bool fa = add_float(in.op_add), fm = in.op_mul == MulOp::kFmul;
            res[0][l] = add_alu(in.op_add, val(in.add_a, fa, l), val(in.add_b, fa, l));
            res[1][size_t(l + int(rot)) % 16] = mul_alu(in.op_mul, val(in.mul_a, fm, l), val(in.mul_b, fm, l));
        }
        const Cond cc[2] = {in.cond_add, in.cond_mul};
        for (int k = 0; k < 2; ++k) {
            if (cc[k] == Cond::kCs || cc[k] == Cond::kCc) return err("condition on C");
            if (cc[k] != Cond::kNever && cc[k] != Cond::kAlways && !flags_ok_) return err("undefined flags");
        }
        bool pass[2][kLanes];
        for (int k = 0; k < 2; ++k)
            for (int l = 0; l < kLanes; ++l) pass[k][l] = cond(cc[k], l);
        if (in.sf) {
            const bool from_add = ldi || (in.op_add != AddOp::kNop && in.cond_add != Cond::kNever);
            if (cc[from_add ? 0 : 1] != Cond::kAlways) return err("flags of a conditional operation");
            for (int l = 0; l < kLanes; ++l) z[l] = res[from_add ? 0 : 1][l] == 0, n[l] = res[from_add ? 0 : 1][l] >> 31;
            flags_ok_ = true;
        }
        if (r5_new_) acc[5] = r5_;
        if (in.sig == Sig::kLdtmu0) {
            auto& q = threaded ? ready_ : requests_;
            if (q.empty()) return err("result without a lookup");
            if (r4_at_ >= 0) return err("two results in r4");
            acc[4] = tmu(q.front());
            q.pop_front();
        } else if (in.sig == Sig::kColorLoad) {
            if (r4_at_ >= 0) return err("two results in r4");
            acc[4] = dest;
        }
        for (int k = 0; k < 2; ++k) {
            const uint8_t w = k ? in.waddr_mul : in.waddr_add;
            const bool file_b = k != (in.ws ? 1 : 0);
            if (w == wr::kNop || cc[k] == Cond::kNever) continue;
            if (!write(in, w, file_b, k, res[k], pass[k])) return false;
        }
        return true;
    }

    bool write(const qpu::Instr& in, uint8_t w, bool file_b, int unit, const L16& v, const bool* pass) {
        auto store = [&](L16& d) {
            for (int l = 0; l < kLanes; ++l) {
                if (!pass[l]) continue;
                if (in.pm && unit == 1 && in.pack != Pack::kNone) {
                    const float c = f(v[l]);
                    const uint32_t b = c >= 1.0f ? 255u : c > 0.0f ? uint32_t(c * 255.0f + 0.5f) : 0u, at = 8 * (uint32_t(in.pack) - uint32_t(Pack::k8a));
                    d[l] = in.pack == Pack::k8888 ? b * 0x01010101u : (d[l] & ~(255u << at)) | b << at;
                } else if (!in.pm && !file_b && w < 32 && in.pack != Pack::kNone) {
                    if (in.pack == Pack::k16a) d[l] = (d[l] & 0xffff0000u) | (v[l] & 0xffff);
                    else d[l] = (d[l] & 0xffffu) | v[l] << 16;
                } else {
                    d[l] = v[l];
                }
            }
        };
        if (!in.pm && in.pack != Pack::kNone && !file_b && in.pack != Pack::k16a && in.pack != Pack::k16b) return err("pack mode without a model");
        if (!in.pm && (in.pack == Pack::k16a || in.pack == Pack::k16b) && !file_b && (unit ? in.op_mul == MulOp::kFmul : add_float(in.op_add)))
            return err("float pack without a model");
        if (w < 32) {
            store((file_b ? rb : ra)[w]);
            (file_b ? wb_ : wa_)[w] = t_;
            return true;
        }
        if (w <= wr::kR3) return store(acc[w - wr::kR0]), true;
        bool all = true;
        for (int l = 0; l < kLanes; ++l) all &= pass[l];
        if (w != wr::kTlbZ && w != wr::kTlbColor && !all) return err("conditional write of a peripheral");
        if (qpu::is_sfu(w)) {
            if (r4_at_ >= 0) return err("SFU busy");
            for (int l = 0; l < kLanes; ++l) {
                const float x = f(v[l]);
                float r;
                if (w == wr::kRecip) r = table(1.0f / x, v[l]);
                else if (w == wr::kRsqrt) r = table(1.0f / std::sqrt(x), v[l]);
                else if (w == wr::kExp) r = std::exp2(x);
                else r = std::log2(x);
                r4_[l] = u(r);
            }
            r4_at_ = t_ + 3;
            return true;
        }
        if (qpu::is_tmu(w)) {
            if (w > wr::kTmu0B) return err("TMU1");
            const bool s = w == wr::kTmu0S;
            lookup_.direct = s && lookup_.coord.empty();
            if (!lookup_.direct) {
                uint32_t c;
                if (!take_uniform(c)) return false;
                lookup_.config.push_back(c);
            }
            lookup_.coord.push_back({w, v});
            if (!s) return true;
            if (requests_.size() + ready_.size() >= (threaded ? 2u : 4u)) return err("result FIFO overflow");
            requests_.push_back(lookup_), lookup_ = Lookup{};
            return true;
        }
        switch (w) {
        case wr::kUnifAddr:
            if (v[0] < stream_base || (v[0] - stream_base) / 4 > uniforms.size()) return err("stream address");
            unif_ = (v[0] - stream_base) / 4, unif_at_ = t_;
            return true;
        case wr::kStencil: stencil.push_back(v[0]); return true;
        case wr::kTlbZ:
            if (z_written || color_written) return err("Z written late or twice");
            z_written = true, z_value = v;
            for (int l = 0; l < kLanes; ++l) z_mask[l] = pass[l] && ms[l];
            if (on_z) on_z(*this);
            for (int l = 0; l < kLanes; ++l)
                if (z_mask[l] && !zpass[l]) ms[l] = 0;
            return true;
        case wr::kTlbColor:
            if (color_written) return err("colour written twice");
            color_written = true, color = v;
            for (int l = 0; l < kLanes; ++l) color_mask[l] = pass[l] && ms[l];
            return true;
        case wr::kVpm:
            if (!write_setup_) return err("VPM write without a setup");
            vpm_out.push_back(v);
            return true;
        case wr::kVpmSetup: {
            const uint32_t s = v[0];
            if ((s & 0x3f00) != 0x1a00) return err("VPM setup");
            if (file_b) {
                if (s & 0x7f) return err("VPM write row");
                write_setup_ = true;
                return true;
            }
            if (reads_.size() >= 2) return err("three VPM read setups");
            const uint32_t num = s >> 20 & 15;
            reads_.push_back({s & 0x3f, num ? num : 16, t_});
            return true;
        }
        default: return err("write of register " + std::to_string(w));
        }
    }

    L16 r5_{};
    bool r5_new_ = false;
};

} // namespace vc4sim
